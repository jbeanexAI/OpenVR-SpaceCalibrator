// Offline replay of Lighthouse watcher recordings through the base-station lock, and a self-test of the drift-monitor
// request handling. Uses the app's own BaseStationLock.cpp and DriftCorrection.cpp.
//
//   LockReplay <watch.csv> [--exclude SERIAL]... [--startup T_SAVED T_CURRENT] [--check] [--quiet]
//   LockReplay --selftest
//
// The CSV is the watcher's format: t,kind,index,serial,class,valid,x,y,z,qw,qx,qy,qz,text with kind "base", "device" or
// "steamvr". Fixtures may add kind "expect" rows whose text is "event <decision> [max corrected mm]" (checked against
// the event nearest to t) or "startup <t_saved> <t_current> <decision>".

#include "../../OpenVR-SpaceCalibrator/BaseStationLock.h"
#include "../../OpenVR-SpaceCalibrator/DriftCorrection.h"
#include "../../TrackerLead.h"

#include <picojson.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace
{
	struct Row
	{
		double t = 0;
		std::string kind;
		int index = -1;
		std::string serial, deviceClass, text;
		bool valid = false;
		lock::Pose pose = lock::Pose::Identity();
	};

	struct Resolved
	{
		lock::Event event;
		lock::Pose before = lock::Pose::Identity(), after = lock::Pose::Identity();
	};

	struct StillCheck
	{
		std::string serial;
		double rawPos = 0, rawRot = 0, correctedPos = 0, correctedRot = 0;
	};

	double Deg(double rad)
	{
		return rad * 180.0 / EIGEN_PI;
	}

	std::vector<std::string> SplitCsv(const std::string &line)
	{
		std::vector<std::string> fields(1);
		bool quoted = false;
		for (size_t i = 0; i < line.size(); i++)
		{
			char c = line[i];
			if (quoted)
			{
				if (c == '"' && i + 1 < line.size() && line[i + 1] == '"')
				{
					fields.back() += '"';
					i++;
				}
				else if (c == '"')
				{
					quoted = false;
				}
				else
				{
					fields.back() += c;
				}
			}
			else if (c == '"')
			{
				quoted = true;
			}
			else if (c == ',')
			{
				fields.emplace_back();
			}
			else if (c != '\r')
			{
				fields.back() += c;
			}
		}
		return fields;
	}

	bool LoadCsv(const std::string &path, std::vector<Row> &rows)
	{
		std::ifstream in(path);
		if (!in)
		{
			fprintf(stderr, "cannot open %s\n", path.c_str());
			return false;
		}
		std::string line;
		if (!std::getline(in, line) || line.compare(0, 6, "t,kind") != 0)
		{
			fprintf(stderr, "%s: not a watcher CSV\n", path.c_str());
			return false;
		}
		while (std::getline(in, line))
		{
			auto f = SplitCsv(line);
			if (f.size() < 14)
				continue;
			Row row;
			row.t = std::atof(f[0].c_str());
			row.kind = f[1];
			row.index = f[2].empty() ? -1 : std::atoi(f[2].c_str());
			row.serial = f[3];
			row.deviceClass = f[4];
			row.valid = f[5] == "1";
			row.text = f[13];
			if (!f[6].empty())
			{
				Eigen::Quaterniond q(std::atof(f[9].c_str()), std::atof(f[10].c_str()), std::atof(f[11].c_str()), std::atof(f[12].c_str()));
				if (q.norm() < 1e-9)
					q = Eigen::Quaterniond::Identity();
				row.pose.linear() = q.normalized().toRotationMatrix();
				row.pose.translation() = Eigen::Vector3d(std::atof(f[6].c_str()), std::atof(f[7].c_str()), std::atof(f[8].c_str()));
			}
			rows.push_back(row);
		}
		std::stable_sort(rows.begin(), rows.end(), [](const Row &a, const Row &b) { return a.t < b.t; });
		return true;
	}

	std::string Clock(double t, double t0)
	{
		char buf[64];
		if (t > 1e9)
		{
			time_t whole = (time_t)t;
			struct tm local;
#ifdef _WIN32
			localtime_s(&local, &whole);
#else
			localtime_r(&whole, &local);
#endif
			strftime(buf, sizeof buf, "%H:%M:%S", &local);
			char out[80];
			snprintf(out, sizeof out, "%s.%03d", buf, (int)((t - std::floor(t)) * 1000.0));
			return out;
		}
		snprintf(buf, sizeof buf, "+%.3f s", t - t0);
		return buf;
	}

	bool Still(const std::vector<const Row *> &samples, double from, double to, lock::Pose &out)
	{
		std::vector<const Row *> in;
		for (auto *row : samples)
		{
			if (row->valid && row->t >= from && row->t < to)
				in.push_back(row);
		}
		if (in.size() < 3)
			return false;

		Eigen::Vector3d median;
		for (int k = 0; k < 3; k++)
		{
			std::vector<double> values;
			for (auto *row : in)
				values.push_back(row->pose.translation()(k));
			std::sort(values.begin(), values.end());
			median(k) = values[values.size() / 2];
		}
		const auto &mid = in[in.size() / 2]->pose;
		for (auto *row : in)
		{
			if ((row->pose.translation() - median).norm() > 0.004)
				return false;
			if (lock::RotationAngle(row->pose.linear() * mid.linear().transpose()) > 0.5 * EIGEN_PI / 180.0)
				return false;
		}
		out = mid;
		out.translation() = median;
		return true;
	}

	std::map<std::string, lock::Pose> BasesAt(const std::vector<Row> &rows, double t)
	{
		std::map<std::string, lock::Pose> out;
		for (const auto &row : rows)
		{
			if (row.t > t)
				break;
			if (row.kind == "base" && row.valid)
				out[row.serial] = row.pose;
		}
		return out;
	}

	void Expect(bool ok, const std::string &what, int &failures)
	{
		printf("  %s %s\n", ok ? "PASS" : "FAIL", what.c_str());
		if (!ok)
			failures++;
	}

	int SelfTest()
	{
		int failures = 0;
		drift::Status status;
		status.calibrated = true;
		status.calibrationChangedAt = 1700000000.5;
		const double now = 1800000000.0;

		auto run = [&](const std::string &datagram, const drift::Status &s, double lastAccepted, bool &accepted) {
			return drift::Handle(drift::ParseRequest(datagram), s, now, lastAccepted, accepted);
		};
		auto correct = [](double tx, double angleDeg, const std::string &extra) {
			double half = angleDeg * EIGEN_PI / 360.0;
			char buf[256];
			snprintf(buf, sizeof buf, "{\"v\":1,\"type\":\"correct\",\"id\":7,\"rotation\":[%.12f,0,%.12f,0],\"translation\":[%.6f,0,0]%s}",
				std::cos(half), std::sin(half), tx, extra.c_str());
			return std::string(buf);
		};
		bool accepted = false;
		std::string reply;

		printf("drift-monitor request self-test\n");

		reply = run("{\"v\":1,\"type\":\"status\"}", status, 0, accepted);
		{
			picojson::value v;
			bool parsed = picojson::parse(v, reply).empty() && v.is<picojson::object>();
			auto obj = parsed ? v.get<picojson::object>() : picojson::object();
			bool shape = parsed && obj["v"].get<double>() == 1 && obj["type"].get<std::string>() == "status" &&
				obj["calibrated"].is<bool>() && obj["calibration_changed_at"].get<double>() == 1700000000.0 &&
				obj["auto_correct"].is<bool>() && obj["lock"].is<picojson::object>() &&
				obj["lock"].get<picojson::object>().count("enabled") && obj["lock"].get<picojson::object>().count("events") &&
				obj["last_correction"].is<picojson::null>();
			Expect(shape && !accepted, "status reply has v, type, calibrated, calibration_changed_at, auto_correct, lock{enabled,events}, last_correction=null: " + reply, failures);
		}

		reply = run(correct(0.01, 1.0, ",\"blend_seconds\":2.0,\"reason\":\"test\""), status, 0, accepted);
		Expect(accepted && reply == "{\"v\":1,\"type\":\"correct\",\"id\":7,\"accepted\":true,\"error\":null}", "1 cm / 1 deg correction accepted: " + reply, failures);

		reply = run(correct(0.05, 3.0, ""), status, 0, accepted);
		Expect(accepted, "exactly 5 cm / 3 deg accepted: " + reply, failures);

		reply = run(correct(0.0501, 1.0, ""), status, 0, accepted);
		Expect(!accepted && reply.find("5 cm limit") != std::string::npos, "5.01 cm rejected: " + reply, failures);

		reply = run(correct(0.0, 3.01, ""), status, 0, accepted);
		Expect(!accepted && reply.find("3 deg limit") != std::string::npos, "3.01 deg rejected: " + reply, failures);

		reply = run(correct(0.01, 1.0, ""), status, now - 60.0, accepted);
		Expect(!accepted && reply.find("need 120 s") != std::string::npos, "correction 60 s after the last one rejected: " + reply, failures);

		reply = run(correct(0.01, 1.0, ""), status, now - 121.0, accepted);
		Expect(accepted, "correction 121 s after the last one accepted: " + reply, failures);

		drift::Status uncalibrated = status;
		uncalibrated.calibrated = false;
		reply = run(correct(0.01, 1.0, ""), uncalibrated, 0, accepted);
		Expect(!accepted && reply.find("not calibrated") != std::string::npos, "rejected when not calibrated: " + reply, failures);

		drift::Status off = status;
		off.autoCorrect = false;
		reply = run(correct(0.01, 1.0, ""), off, 0, accepted);
		Expect(!accepted && reply.find("turned off") != std::string::npos, "rejected when the toggle is off: " + reply, failures);

		reply = run(correct(0.08, 4.0, ""), status, now - 10.0, accepted);
		Expect(!accepted && reply.find("5 cm") != std::string::npos && reply.find("3 deg") != std::string::npos &&
			reply.find("120 s") != std::string::npos, "every failed cap is reported: " + reply, failures);

		reply = run("{\"v\":1,\"type\":\"correct\",\"rotation\":[1,0,0,0],\"translation\":[0,0,0]}", status, 0, accepted);
		Expect(!accepted && reply.find("\"id\":null") != std::string::npos && reply.find("\"accepted\":false") != std::string::npos,
			"missing id rejected: " + reply, failures);

		reply = run("{\"v\":1,\"type\":\"correct\",\"id\":3,\"rotation\":[0.5,0,0,0],\"translation\":[0,0,0]}", status, 0, accepted);
		Expect(!accepted && reply.find("unit quaternion") != std::string::npos, "non-unit quaternion rejected: " + reply, failures);

		reply = run("{\"v\":1,\"type\":\"correct\",\"id\":3,\"rotation\":[1,0,0,0],\"translation\":[0,0,0],\"blend_seconds\":-1}", status, 0, accepted);
		Expect(!accepted && reply.find("blend_seconds") != std::string::npos, "negative blend_seconds rejected: " + reply, failures);

		auto parsed = drift::ParseRequest("{\"v\":1,\"type\":\"correct\",\"id\":4,\"rotation\":[1,0,0,0],\"translation\":[0,0.01,0]}");
		Expect(parsed.error.empty() && parsed.blendSeconds == 2.0, "blend_seconds defaults to 2.0", failures);

		reply = run("not json", status, 0, accepted);
		Expect(!accepted && reply.find("\"type\":\"error\"") != std::string::npos, "invalid JSON gets an error reply: " + reply, failures);

		reply = run("{\"v\":2,\"type\":\"status\"}", status, 0, accepted);
		Expect(!accepted && reply.find("unsupported version") != std::string::npos, "v=2 rejected: " + reply, failures);

		reply = run("{\"v\":1,\"type\":\"reset\"}", status, 0, accepted);
		Expect(!accepted && reply.find("unknown type") != std::string::npos, "unknown type rejected: " + reply, failures);

		drift::Status withLast = status;
		withLast.hasLastCorrection = true;
		withLast.last.id = 7;
		withLast.last.state = "blending";
		withLast.last.acceptedAt = now;
		withLast.last.reason = "drift \"test\"";
		reply = drift::StatusReply(withLast);
		{
			picojson::value v;
			bool ok = picojson::parse(v, reply).empty() && v.get("last_correction").is<picojson::object>() &&
				v.get("last_correction").get("applied_at").is<picojson::null>() &&
				v.get("last_correction").get("reason").get<std::string>() == "drift \"test\"";
			Expect(ok, "last_correction while blending: " + reply, failures);
		}

		drift::Pose delta = drift::ToPose(drift::Quaternion(Eigen::AngleAxisd(2.0 * EIGEN_PI / 180.0, Eigen::Vector3d::UnitY())), Eigen::Vector3d(0.04, 0, 0));
		drift::Pose half = drift::Blend(delta, 0.5);
		Expect(std::abs(Deg(lock::RotationAngle(Eigen::Matrix3d(half.linear()))) - 1.0) < 1e-9 && std::abs(half.translation().x() - 0.02) < 1e-12,
			"blend at 50% is half the rotation and translation", failures);

		printf("body tracker lead self-test\n");
		using lead::Group;
		struct RoleCase
		{
			const char *role;
			Group group;
		};
		const RoleCase roles[] = {
			{ "TrackerRole_Waist", Group::Waist }, { "TrackerRole_LeftFoot", Group::Feet }, { "TrackerRole_RightFoot", Group::Feet },
			{ "TrackerRole_LeftAnkle", Group::Feet }, { "TrackerRole_RightAnkle", Group::Feet }, { "TrackerRole_Chest", Group::Other },
			{ "TrackerRole_LeftShoulder", Group::Other }, { "TrackerRole_RightShoulder", Group::Other }, { "TrackerRole_LeftElbow", Group::Other },
			{ "TrackerRole_RightElbow", Group::Other }, { "TrackerRole_LeftKnee", Group::Other }, { "TrackerRole_RightKnee", Group::Other },
			{ "TrackerRole_LeftWrist", Group::Other }, { "TrackerRole_RightWrist", Group::Other }, { "", Group::Other },
			{ "TrackerRole_Handed", Group::None }, { "TrackerRole_Camera", Group::None }, { "TrackerRole_Keyboard", Group::None },
			{ "TrackerRole_None", Group::None }, { "TrackerRole_Tail", Group::None }, { "trackerrole_waist", Group::None },
		};
		std::string wrong;
		for (const auto &c : roles)
		{
			if (lead::GroupForRole(c.role) != c.group)
				wrong += std::string(" ") + (c.role[0] ? c.role : "(unassigned)") + "->" + lead::GroupName(lead::GroupForRole(c.role));
		}
		Expect(wrong.empty(), "roles: waist; feet and ankles; other body roles and unassigned; nothing for held, camera, keyboard, disabled and unknown" + wrong, failures);

		Expect(lead::RoleKey("htc/vive_trackerLHR-0000TEST", "LHR-0000TEST") == "/devices/htc/vive_trackerLHR-0000TEST",
			"role key is /devices/ + the registered device type", failures);
		Expect(lead::RoleKey("", "LHR-0000TEST") == "/devices/htc/vive_trackerLHR-0000TEST", "role key falls back to the serial", failures);

		Expect(lead::IsBodyTracker(3, "lighthouse") && !lead::IsBodyTracker(1, "lighthouse") && !lead::IsBodyTracker(2, "lighthouse") &&
			!lead::IsBodyTracker(4, "lighthouse") && !lead::IsBodyTracker(3, "alvr_server") && !lead::IsBodyTracker(3, ""),
			"only Lighthouse generic trackers get a lead (not the HMD, controllers, base stations or other drivers' trackers)", failures);

		lead::Leads leads;
		leads.waistMs = 40;
		leads.feetMs = 200;
		leads.otherMs = -5;
		Expect(lead::LeadMs(Group::Waist, leads) == 40 && lead::LeadMs(Group::Feet, leads) == 150 && lead::LeadMs(Group::Other, leads) == 0 &&
			lead::LeadMs(Group::None, leads) == 0, "leads are clamped to 0-150 ms and non-body roles get none", failures);
		leads.waistMs = std::numeric_limits<double>::quiet_NaN();
		Expect(lead::LeadMs(Group::Waist, leads) == 0, "a NaN setting means no lead", failures);

		lead::PoseState pose;
		pose.poseTimeOffset = -0.002;
		pose.velocity[0] = 0.8;
		pose.angularVelocity[1] = 2.0;
		pose.poseIsValid = pose.deviceIsConnected = pose.trackingOk = true;
		Expect(std::abs(lead::ApplyLead(pose, 0.05) + 0.052) < 1e-12, "a valid, tracking pose reports itself 50 ms older", failures);
		Expect(lead::ApplyLead(pose, 0) == -0.002 && lead::ApplyLead(pose, -0.01) == -0.002, "no lead leaves poseTimeOffset alone", failures);
		Expect(std::abs(lead::ApplyLead(pose, 0.3) + 0.152) < 1e-12, "the lead is capped at 150 ms", failures);

		auto unchanged = [&](lead::PoseState s) { return lead::ApplyLead(s, 0.05) == s.poseTimeOffset; };
		lead::PoseState s = pose;
		s.poseIsValid = false;
		bool ok = unchanged(s);
		s = pose;
		s.deviceIsConnected = false;
		ok = ok && unchanged(s);
		s = pose;
		s.trackingOk = false;
		ok = ok && unchanged(s);
		Expect(ok, "no lead for invalid, disconnected or not-tracking poses", failures);

		s = pose;
		s.velocity[2] = std::numeric_limits<double>::quiet_NaN();
		ok = unchanged(s);
		s = pose;
		s.angularVelocity[0] = std::numeric_limits<double>::infinity();
		ok = ok && unchanged(s);
		s = pose;
		s.velocity[0] = 11.0;
		ok = ok && unchanged(s);
		s = pose;
		s.angularVelocity[1] = 41.0;
		ok = ok && unchanged(s);
		Expect(ok, "no lead when velocities are NaN, infinite or implausible (over 10 m/s or 40 rad/s)", failures);

		s = pose;
		s.velocity[0] = 0;
		s.angularVelocity[1] = 0;
		Expect(std::abs(lead::ApplyLead(s, 0.05) + 0.052) < 1e-12, "a still tracker still gets the lead (zero velocity extrapolates to the same place)", failures);

		printf("%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
		return failures ? 1 : 0;
	}
}

int main(int argc, char **argv)
{
	if (argc >= 2 && std::string(argv[1]) == "--selftest")
		return SelfTest();

	if (argc < 2)
	{
		fprintf(stderr, "usage: LockReplay <watch.csv> [--exclude SERIAL]... [--startup T_SAVED T_CURRENT] [--check] [--quiet]\n"
			"       LockReplay --selftest\n");
		return 2;
	}

	std::string path = argv[1];
	std::set<std::string> excluded;
	bool check = false, quiet = false;
	std::vector<std::pair<double, double>> startups;
	for (int i = 2; i < argc; i++)
	{
		std::string arg = argv[i];
		if (arg == "--exclude" && i + 1 < argc)
			excluded.insert(argv[++i]);
		else if (arg == "--startup" && i + 2 < argc)
		{
			double a = std::atof(argv[++i]);
			double b = std::atof(argv[++i]);
			startups.emplace_back(a, b);
		}
		else if (arg == "--check")
			check = true;
		else if (arg == "--quiet")
			quiet = true;
		else
		{
			fprintf(stderr, "unknown argument %s\n", arg.c_str());
			return 2;
		}
	}

	std::vector<Row> rows;
	if (!LoadCsv(path, rows) || rows.empty())
		return 2;
	const double t0 = rows.front().t;

	std::map<std::string, std::vector<const Row *>> deviceRows;
	for (const auto &row : rows)
	{
		if (row.kind == "device")
			deviceRows[row.serial].push_back(&row);
	}

	lock::BaseStationLock baseLock;
	std::set<int> registered;
	lock::Pose calibration = lock::Pose::Identity();
	std::vector<Resolved> resolved;

	auto handle = [&](const std::vector<lock::Event> &events) {
		for (const auto &event : events)
		{
			Resolved r;
			r.event = event;
			r.before = calibration;
			if (event.decision == lock::Decision::Corrected)
				calibration = calibration * event.universeDelta.inverse();
			r.after = calibration;
			resolved.push_back(r);
		}
	};

	for (const auto &row : rows)
	{
		if (row.kind != "base" && row.kind != "device")
			continue;
		if (!registered.count(row.index))
		{
			lock::DeviceKind kind = lock::DeviceKind::Ignored;
			if (row.deviceClass == "TrackingReference")
				kind = lock::DeviceKind::BaseStation;
			else if ((row.deviceClass == "Controller" || row.deviceClass == "GenericTracker") && !excluded.count(row.serial))
				kind = lock::DeviceKind::Tracked;
			baseLock.SetDevice(row.index, kind, row.serial);
			registered.insert(row.index);
		}
		lock::PoseSample sample;
		sample.device = row.index;
		sample.time = row.t;
		sample.pose = row.pose;
		sample.valid = row.valid;
		baseLock.Push(sample);
		handle(baseLock.Poll(row.t));
	}
	handle(baseLock.Poll(std::numeric_limits<double>::infinity()));

	std::map<std::string, int> counts;
	double maxRaw = 0, maxCorrected = 0, maxCorrectedRot = 0;
	int stillChecks = 0;
	std::vector<std::vector<StillCheck>> perEvent;

	for (size_t i = 0; i < resolved.size(); i++)
	{
		const auto &r = resolved[i];
		const auto &event = r.event;
		counts[lock::DecisionName(event.decision)]++;

		double preStart = event.time - 1.5, postEnd = event.lastChange + 2.0;
		if (i > 0)
			preStart = std::max(preStart, resolved[i - 1].event.lastChange + 0.05);
		if (i + 1 < resolved.size())
			postEnd = std::min(postEnd, resolved[i + 1].event.time - 0.01);

		std::vector<StillCheck> checks;
		for (const auto &kv : deviceRows)
		{
			lock::Pose pre, post;
			if (!Still(kv.second, preStart, event.time - 0.01, pre))
				continue;
			if (!Still(kv.second, event.lastChange + 0.25, postEnd, post))
				continue;
			StillCheck c;
			c.serial = kv.first;
			c.rawPos = (post.translation() - pre.translation()).norm();
			c.rawRot = lock::RotationAngle(post.linear() * pre.linear().transpose());
			lock::Pose a = r.before * pre, b = r.after * post;
			c.correctedPos = (b.translation() - a.translation()).norm();
			c.correctedRot = lock::RotationAngle(b.linear() * a.linear().transpose());
			checks.push_back(c);
			stillChecks++;
			maxRaw = std::max(maxRaw, c.rawPos);
			maxCorrected = std::max(maxCorrected, c.correctedPos);
			maxCorrectedRot = std::max(maxCorrectedRot, c.correctedRot);
		}
		perEvent.push_back(checks);

		if (quiet && event.decision == lock::Decision::Unchanged && checks.empty())
			continue;

		printf("%s %-12s %-7s %s\n", Clock(event.time, t0).c_str(), lock::DecisionName(event.decision), event.source.c_str(), event.detail.c_str());
		if (!quiet)
		{
			for (const auto &m : event.devices)
			{
				if (m.usable)
					printf("    device %-14s %s (noise %.2f mm)\n", m.serial.c_str(), m.jumped ? "jumped" : "steady", m.noisePos * 1000.0);
				else
					printf("    device %-14s not used: %s\n", m.serial.c_str(), m.why.c_str());
			}
		}
		for (const auto &c : checks)
		{
			printf("    still %-14s raw %6.1f mm %5.2f deg -> corrected %6.1f mm %5.2f deg%s\n", c.serial.c_str(), c.rawPos * 1000.0,
				Deg(c.rawRot), c.correctedPos * 1000.0, Deg(c.correctedRot), excluded.count(c.serial) ? "  (left out of the lock)" : "");
		}
	}

	printf("\n%d events:", (int)resolved.size());
	for (const auto &kv : counts)
		printf(" %d %s", kv.second, kv.first.c_str());
	printf("\n%d still-device checks: largest raw jump %.1f mm, largest corrected jump %.1f mm / %.2f deg\n", stillChecks,
		maxRaw * 1000.0, maxCorrected * 1000.0, Deg(maxCorrectedRot));

	for (const auto &s : startups)
	{
		auto saved = BasesAt(rows, s.first), current = BasesAt(rows, s.second);
		auto result = lock::CompareBaseSets(saved, current);
		printf("startup check %s vs %s: %s, %s\n", Clock(s.first, t0).c_str(), Clock(s.second, t0).c_str(), lock::DecisionName(result.decision),
			result.detail.c_str());
	}

	int failures = 0;
	if (check)
	{
		printf("\nexpectations:\n");
		for (const auto &row : rows)
		{
			if (row.kind != "expect")
				continue;
			std::istringstream in(row.text);
			std::string what;
			in >> what;
			if (what == "event")
			{
				std::string decision;
				double maxMm = -1;
				in >> decision;
				if (!(in >> maxMm))
					maxMm = -1;
				int best = -1;
				for (size_t i = 0; i < resolved.size(); i++)
				{
					if (std::abs(resolved[i].event.time - row.t) <= 1.0 &&
						(best < 0 || std::abs(resolved[i].event.time - row.t) < std::abs(resolved[best].event.time - row.t)))
						best = (int)i;
				}
				char label[160];
				snprintf(label, sizeof label, "%s: event %s%s", Clock(row.t, t0).c_str(), decision.c_str(),
					maxMm >= 0 ? (", still devices within " + std::to_string(maxMm).substr(0, 4) + " mm").c_str() : "");
				if (best < 0)
				{
					Expect(false, std::string(label) + " (no event found)", failures);
					continue;
				}
				bool ok = lock::DecisionName(resolved[best].event.decision) == decision;
				double worst = 0;
				for (const auto &c : perEvent[best])
					worst = std::max(worst, c.correctedPos * 1000.0);
				if (maxMm >= 0)
					ok = ok && !perEvent[best].empty() && worst <= maxMm;
				char got[128];
				snprintf(got, sizeof got, " (got %s, worst still device %.2f mm over %d)", lock::DecisionName(resolved[best].event.decision), worst,
					(int)perEvent[best].size());
				Expect(ok, std::string(label) + got, failures);
			}
			else if (what == "startup")
			{
				double a = 0, b = 0;
				std::string decision;
				in >> a >> b >> decision;
				auto result = lock::CompareBaseSets(BasesAt(rows, a), BasesAt(rows, b));
				Expect(lock::DecisionName(result.decision) == decision,
					"startup " + decision + " (got " + lock::DecisionName(result.decision) + ": " + result.detail + ")", failures);
			}
		}
		printf("%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
	}
	return failures ? 1 : 0;
}
