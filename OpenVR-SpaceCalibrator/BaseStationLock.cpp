#include "BaseStationLock.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>

namespace lock
{
	namespace
	{
		double Deg(double rad)
		{
			return rad * 180.0 / EIGEN_PI;
		}

		Pose Extrapolate(const PoseSample &a, const PoseSample &b, double time)
		{
			double dt = b.time - a.time;
			double ratio = dt > 1e-9 ? (time - b.time) / dt : 0.0;

			Eigen::AngleAxisd step(Eigen::Matrix3d(b.pose.linear() * a.pose.linear().transpose()));
			Pose out = Pose::Identity();
			out.linear() = Eigen::AngleAxisd(step.angle() * ratio, step.axis()).toRotationMatrix() * b.pose.linear();
			out.translation() = b.pose.translation() + (b.pose.translation() - a.pose.translation()) * ratio;
			return out;
		}

		// Least-squares straight line through the positions of samples[from, to), evaluated at `time`.
		Eigen::Vector3d FitPosition(const std::vector<PoseSample> &samples, size_t from, size_t to, double time)
		{
			double n = 0, st = 0, stt = 0;
			Eigen::Vector3d sp = Eigen::Vector3d::Zero(), stp = Eigen::Vector3d::Zero();
			for (size_t i = from; i < to; i++)
			{
				double t = samples[i].time - time;
				Eigen::Vector3d p = samples[i].pose.translation();
				n += 1;
				st += t;
				stt += t * t;
				sp += p;
				stp += t * p;
			}
			double det = n * stt - st * st;
			if (n < 2 || std::abs(det) < 1e-12)
				return sp / std::max(n, 1.0);
			return (stt * sp - st * stp) / det;
		}

		void Residual(const Pose &predicted, const Pose &actual, double &pos, double &rot)
		{
			pos = (actual.translation() - predicted.translation()).norm();
			rot = RotationAngle(actual.linear() * predicted.linear().transpose());
		}

		double Median(std::vector<double> values)
		{
			if (values.empty())
				return 0;
			std::sort(values.begin(), values.end());
			size_t mid = values.size() / 2;
			return values.size() % 2 ? values[mid] : 0.5 * (values[mid - 1] + values[mid]);
		}

		void Difference(const Pose &a, const Pose &b, const std::vector<Eigen::Vector3d> &points, double &pos, double &rot)
		{
			pos = 0;
			for (const auto &p : points)
				pos = std::max(pos, (a * p - b * p).norm());
			rot = RotationAngle(a.linear() * b.linear().transpose());
		}

		std::vector<size_t> LargestAgreeingGroup(const std::vector<Pose> &transforms, const std::vector<Eigen::Vector3d> &points, double tolPos, double tolRot)
		{
			std::vector<size_t> best;
			for (size_t seed = 0; seed < transforms.size(); seed++)
			{
				std::vector<size_t> group;
				for (size_t j = 0; j < transforms.size(); j++)
				{
					double pos, rot;
					Difference(transforms[seed], transforms[j], points, pos, rot);
					if (pos <= tolPos && rot <= tolRot)
						group.push_back(j);
				}
				if (group.size() > best.size())
					best = group;
			}
			return best;
		}

		Pose FitPairs(const std::vector<Pose> &from, const std::vector<Pose> &to)
		{
			std::vector<Eigen::Vector3d> a, b;
			for (size_t i = 0; i < from.size(); i++)
			{
				auto pa = PosePoints(from[i]), pb = PosePoints(to[i]);
				a.insert(a.end(), pa.begin(), pa.end());
				b.insert(b.end(), pb.begin(), pb.end());
			}
			return FitRigid(a, b);
		}

		std::string Format(const char *fmt, ...)
		{
			char buf[512];
			va_list args;
			va_start(args, fmt);
			vsnprintf(buf, sizeof buf, fmt, args);
			va_end(args);
			return buf;
		}

		std::string ShortSerial(const std::string &serial)
		{
			return serial.size() > 4 ? serial.substr(serial.size() - 4) : serial;
		}
	}

	const char *DecisionName(Decision decision)
	{
		switch (decision)
		{
		case Decision::Unchanged: return "unchanged";
		case Decision::Corrected: return "corrected";
		case Decision::Inconsistent: return "inconsistent";
		default: return "no data";
		}
	}

	double RotationAngle(const Eigen::Matrix3d &rotation)
	{
		double c = (rotation.trace() - 1.0) / 2.0;
		return std::acos(std::max(-1.0, std::min(1.0, c)));
	}

	std::vector<Eigen::Vector3d> PosePoints(const Pose &pose)
	{
		const double s = 0.1;
		return {
			pose * Eigen::Vector3d(0, 0, 0),
			pose * Eigen::Vector3d(s, 0, 0),
			pose * Eigen::Vector3d(0, s, 0),
			pose * Eigen::Vector3d(0, 0, s),
		};
	}

	Pose FitRigid(const std::vector<Eigen::Vector3d> &from, const std::vector<Eigen::Vector3d> &to)
	{
		Pose out = Pose::Identity();
		if (from.empty() || from.size() != to.size())
			return out;

		Eigen::Vector3d cf = Eigen::Vector3d::Zero(), ct = Eigen::Vector3d::Zero();
		for (size_t i = 0; i < from.size(); i++)
		{
			cf += from[i];
			ct += to[i];
		}
		cf /= (double)from.size();
		ct /= (double)to.size();

		Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
		for (size_t i = 0; i < from.size(); i++)
			h += (from[i] - cf) * (to[i] - ct).transpose();

		Eigen::JacobiSVD<Eigen::Matrix3d> svd(h, Eigen::ComputeFullU | Eigen::ComputeFullV);
		Eigen::Matrix3d d = Eigen::Matrix3d::Identity();
		d(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0 ? -1.0 : 1.0;
		out.linear() = svd.matrixV() * d * svd.matrixU().transpose();
		out.translation() = ct - out.linear() * cf;
		return out;
	}

	std::string Describe(const Pose &delta)
	{
		Eigen::Vector3d forward = delta.linear() * Eigen::Vector3d(0, 0, -1);
		double yaw = Deg(std::atan2(-forward.x(), -forward.z()));
		return Format("%.1f deg (yaw %.2f deg), %.1f mm at origin",
			Deg(RotationAngle(delta.linear())), yaw, delta.translation().norm() * 1000.0);
	}

	void BaseStationLock::SetDevice(int id, DeviceKind kind, const std::string &serial)
	{
		auto &info = devices[id];
		if (info.kind != kind || info.serial != serial)
			history.erase(id);
		info.kind = kind;
		info.serial = serial;
	}

	void BaseStationLock::ForgetDevices()
	{
		devices.clear();
		history.clear();
	}

	bool BaseStationLock::HasBasePose(const std::string &serial) const
	{
		return basePoses.count(serial) > 0;
	}

	std::map<std::string, Pose> BaseStationLock::BasePoses() const
	{
		return basePoses;
	}

	void BaseStationLock::Push(const PoseSample &sample)
	{
		latest = std::max(latest, sample.time);

		auto info = devices.find(sample.device);
		if (info == devices.end() || info->second.kind == DeviceKind::Ignored)
			return;

		if (info->second.kind == DeviceKind::Tracked)
		{
			history[sample.device].push_back(sample);
			return;
		}

		if (!sample.valid)
			return;

		const auto &serial = info->second.serial;
		auto known = basePoses.find(serial);
		if (known == basePoses.end())
		{
			basePoses[serial] = sample.pose;
			return;
		}

		double move = (sample.pose.translation() - known->second.translation()).norm();
		double rot = RotationAngle(sample.pose.linear() * known->second.linear().transpose());
		if (move < 1e-6 && rot < 1e-6)
			return;

		BaseChange change{ serial, known->second, sample.pose };
		known->second = sample.pose;

		if (!pending.empty() && sample.time - pending.back().last <= options.mergeWindow)
		{
			auto &event = pending.back();
			auto existing = event.bases.find(serial);
			if (existing != event.bases.end())
				existing->second.after = sample.pose;
			else
				event.bases[serial] = change;
			event.last = std::max(event.last, sample.time);
		}
		else
		{
			Pending event;
			event.first = event.last = sample.time;
			event.bases[serial] = change;
			pending.push_back(event);
		}
	}

	std::vector<Event> BaseStationLock::Poll(double now)
	{
		now = std::max(now, latest);
		std::vector<Event> out;
		while (!pending.empty() && pending.front().last + options.postWindow < now)
		{
			double end = pending.front().last + options.postWindow;
			if (pending.size() > 1)
				end = std::min(end, pending[1].first - options.slack);
			out.push_back(Resolve(pending.front(), end));
			pending.erase(pending.begin());
		}
		TrimHistory();
		return out;
	}

	void BaseStationLock::TrimHistory()
	{
		double cutoff = latest - options.history;
		if (!pending.empty())
			cutoff = std::min(cutoff, pending.front().first - options.preWindow - 0.5);

		for (auto &kv : history)
		{
			auto &samples = kv.second;
			while (!samples.empty() && samples.front().time < cutoff)
				samples.pop_front();
		}
	}

	DeviceMeasurement BaseStationLock::Measure(int device, const Pending &event, double end) const
	{
		DeviceMeasurement m;
		m.device = device;
		m.serial = devices.at(device).serial;

		auto it = history.find(device);
		if (it == history.end() || it->second.empty())
		{
			m.why = "no samples";
			return m;
		}

		double start = event.first - options.slack;
		std::vector<PoseSample> samples;
		for (const auto &s : it->second)
		{
			if (s.time < event.first - options.preWindow || s.time > end)
				continue;
			if (!s.valid)
			{
				if (s.time >= start - options.maxGap)
				{
					m.why = "not tracking during the change";
					return m;
				}
				continue;
			}
			if (!samples.empty() && s.time - samples.back().time < options.minSpacing)
				continue;
			samples.push_back(s);
		}

		size_t firstAfter = 0;
		while (firstAfter < samples.size() && samples[firstAfter].time < start)
			firstAfter++;

		if (firstAfter < 4)
		{
			m.why = "too few samples before the change";
			return m;
		}
		if (samples.size() - firstAfter < 2)
		{
			m.why = "too few samples after the change";
			return m;
		}

		auto gapBefore = [&](size_t k) { return samples[k].time - samples[k - 1].time; };

		std::vector<double> prePos, preRot;
		for (size_t k = 2; k < firstAfter; k++)
		{
			if (gapBefore(k) > options.maxGap || gapBefore(k - 1) > options.maxGap)
				continue;
			double pos, rot;
			Residual(Extrapolate(samples[k - 2], samples[k - 1], samples[k].time), samples[k].pose, pos, rot);
			prePos.push_back(pos);
			preRot.push_back(rot);
		}
		if (prePos.size() < 2)
		{
			m.why = "too few samples before the change";
			return m;
		}

		m.noisePos = Median(prePos);
		m.noiseRot = Median(preRot);
		if (m.noisePos > options.maxNoisePos || m.noiseRot > options.maxNoiseRot)
		{
			m.why = Format("moving too fast to measure (%.1f mm, %.2f deg per sample)", m.noisePos * 1000.0, Deg(m.noiseRot));
			return m;
		}

		double tolPos = std::max(options.minJumpPos, options.noiseFactor * m.noisePos);
		double tolRot = std::max(options.minJumpRot, options.noiseFactor * m.noiseRot);

		// Each significant step re-bases the earlier samples, so a jump that the driver spreads over a few samples is
		// chained into one.
		std::vector<PoseSample> work = samples;
		Pose cumulative = Pose::Identity();
		size_t firstJump = 0, lastJump = 0;
		int steps = 0;
		for (size_t k = firstAfter; k < work.size(); k++)
		{
			if (gapBefore(k) > options.maxGap || gapBefore(k - 1) > options.maxGap)
			{
				m.why = "gap in samples during the change";
				return m;
			}

			Pose predicted = Extrapolate(work[k - 2], work[k - 1], work[k].time);
			double pos, rot;
			Residual(predicted, work[k].pose, pos, rot);
			if (pos <= tolPos && rot <= tolRot)
				continue;

			if (++steps > options.maxSteps)
			{
				m.why = "unsteady after the change";
				return m;
			}
			Pose jump = work[k].pose * predicted.inverse();
			if (steps == 1)
			{
				m.before = predicted;
				firstJump = k;
			}
			cumulative = jump * cumulative;
			for (size_t j = 0; j < k; j++)
				work[j].pose = jump * work[j].pose;
			lastJump = k;
		}
		m.jumped = steps > 0;

		if (m.jumped && work.size() - lastJump < 3)
		{
			m.why = "no samples after the jump to confirm it";
			return m;
		}
		if (m.jumped && samples[lastJump].time - samples[firstJump].time > options.maxStepSpread)
		{
			m.why = "unsteady after the change";
			return m;
		}

		if (m.jumped)
		{
			// Average out sample noise: straight-line fits through a few samples on each side of the jump.
			const size_t span = 8;
			const double reach = 0.3;
			double t = 0.5 * (samples[firstJump].time + samples[lastJump].time);
			size_t from = firstJump;
			while (from > 0 && firstJump - (from - 1) <= span && t - samples[from - 1].time <= reach)
				from--;
			size_t to = lastJump;
			while (to < samples.size() && to - lastJump < span && samples[to].time - t <= reach)
				to++;
			if (firstJump - from >= 2 && to - lastJump >= 2)
			{
				Pose before = m.before;
				before.translation() = FitPosition(samples, from, firstJump, t);
				Pose fitted = Pose::Identity();
				fitted.linear() = cumulative.linear();
				fitted.translation() = FitPosition(samples, lastJump, to, t) - cumulative.linear() * before.translation();
				m.before = before;
				cumulative = fitted;
			}
		}

		if (!m.jumped)
			m.before = samples[firstAfter].pose;
		m.jump = cumulative;
		m.usable = true;
		return m;
	}

	Event BaseStationLock::Resolve(const Pending &pending, double end)
	{
		Event event;
		event.time = pending.first;
		event.lastChange = pending.last;
		event.basesKnown = (int)basePoses.size();
		for (const auto &kv : pending.bases)
			event.bases.push_back(kv.second);

		std::vector<Pose> baseDeltas;
		std::vector<Eigen::Vector3d> basePoints;
		double largestMove = 0, largestRot = 0;
		for (const auto &change : event.bases)
		{
			Pose delta = change.after * change.before.inverse();
			baseDeltas.push_back(delta);
			basePoints.push_back(change.before.translation());
			largestMove = std::max(largestMove, (change.after.translation() - change.before.translation()).norm());
			largestRot = std::max(largestRot, RotationAngle(delta.linear()));
		}
		auto baseGroup = LargestAgreeingGroup(baseDeltas, basePoints, options.baseAgreePos, options.baseAgreeRot);
		bool baseConsensus = baseGroup.size() >= 2;
		Pose consensus = Pose::Identity();
		if (baseConsensus)
		{
			std::vector<Pose> from, to;
			for (size_t i : baseGroup)
			{
				from.push_back(event.bases[i].before);
				to.push_back(event.bases[i].after);
			}
			consensus = FitPairs(from, to);
		}
		bool aloneJump = event.bases.size() == 1 && (largestMove > options.loneBaseJumpPos || largestRot > options.loneBaseJumpRot);

		std::string bases;
		for (const auto &change : event.bases)
		{
			Pose delta = change.after * change.before.inverse();
			bases += Format("%s%s %.1f cm/%.2f deg", bases.empty() ? "" : ", ", ShortSerial(change.serial).c_str(),
				(change.after.translation() - change.before.translation()).norm() * 100.0, Deg(RotationAngle(delta.linear())));
		}
		std::string baseSummary = Format("%d of %d bases moved (%s)", (int)event.bases.size(), event.basesKnown, bases.c_str());
		if (baseConsensus && event.bases.size() >= 2)
			baseSummary += Format(", %d agree on %s", (int)baseGroup.size(), Describe(consensus).c_str());

		std::vector<size_t> usable;
		std::vector<Pose> jumps;
		std::vector<Eigen::Vector3d> devicePoints;
		for (const auto &kv : devices)
		{
			if (kv.second.kind != DeviceKind::Tracked)
				continue;
			auto m = Measure(kv.first, pending, end);
			if (m.usable)
			{
				usable.push_back(event.devices.size());
				jumps.push_back(m.jump);
				devicePoints.push_back(m.before.translation());
			}
			event.devices.push_back(m);
		}

		if (!usable.empty())
		{
			std::vector<size_t> jumped, steady;
			std::vector<Pose> jumpTransforms;
			std::vector<Eigen::Vector3d> jumpPoints;
			for (size_t i = 0; i < usable.size(); i++)
			{
				if (event.devices[usable[i]].jumped)
				{
					jumped.push_back(usable[i]);
					jumpTransforms.push_back(jumps[i]);
					jumpPoints.push_back(devicePoints[i]);
				}
				else
				{
					steady.push_back(usable[i]);
				}
			}

			std::vector<size_t> group;
			for (size_t g : LargestAgreeingGroup(jumpTransforms, jumpPoints, options.deviceAgreePos, options.deviceAgreeRot))
				group.push_back(jumped[g]);

			double groupMove = 0;
			for (size_t i : group)
			{
				const auto &m = event.devices[i];
				groupMove = std::max(groupMove, (m.jump * m.before.translation() - m.before.translation()).norm());
			}

			size_t n = usable.size();
			bool corroborated = (baseConsensus && event.bases.size() >= 2) || aloneJump;
			event.source = "devices";
			if (jumped.empty() || steady.size() * 3 >= n * 2)
			{
				event.decision = Decision::Unchanged;
				event.devicesAgreeing = (int)steady.size();
				event.detail = Format("%s; %d of %d device(s) stayed put", baseSummary.c_str(), (int)steady.size(), (int)n);
			}
			else if ((group.size() >= 2 && group.size() * 3 >= n * 2) || (n == 1 && corroborated))
			{
				std::vector<Pose> from, to;
				for (size_t i : group)
				{
					from.push_back(event.devices[i].before);
					to.push_back(event.devices[i].jump * event.devices[i].before);
				}
				event.universeDelta = FitPairs(from, to);
				event.decision = Decision::Corrected;
				event.devicesAgreeing = (int)group.size();
				event.detail = Format("%s; %d of %d device(s) jumped %.1f mm together: %s", baseSummary.c_str(), (int)group.size(), (int)n,
					groupMove * 1000.0, Describe(event.universeDelta).c_str());
			}
			else
			{
				event.decision = Decision::Inconsistent;
				event.devicesAgreeing = (int)group.size();
				if (n == 1)
					event.detail = Format("%s; only device %s jumped (%.1f mm) and nothing confirms a universe change", baseSummary.c_str(),
						ShortSerial(event.devices[jumped[0]].serial).c_str(), groupMove * 1000.0);
				else
					event.detail = Format("%s; devices disagree (%d jumped together, %d steady, %d measured)", baseSummary.c_str(),
						(int)group.size(), (int)steady.size(), (int)n);
			}
		}
		else if (baseConsensus)
		{
			double move = 0;
			for (const auto &p : basePoints)
				move = std::max(move, (consensus * p - p).norm());
			if (move >= options.minJumpPos || RotationAngle(consensus.linear()) >= options.minJumpRot)
			{
				event.decision = Decision::Corrected;
				event.source = "bases";
				event.universeDelta = consensus;
				event.detail = Format("%s; no device to measure, using the bases' shared transform", baseSummary.c_str());
			}
			else
			{
				event.decision = Decision::Unchanged;
				event.source = "bases";
				event.detail = baseSummary;
			}
		}
		else if (event.bases.size() == 1)
		{
			event.decision = Decision::Unchanged;
			event.source = "bases";
			event.detail = Format("%s; single-base refinement, no device to check", baseSummary.c_str());
		}
		else
		{
			event.decision = Decision::Inconsistent;
			event.source = "bases";
			event.detail = Format("%s; bases moved differently and no device to check", baseSummary.c_str());
		}

		if (!inconsistent.empty() && event.bases.size() >= 2 && baseConsensus)
		{
			double pos, rot;
			Difference(consensus, loneJumpDelta, basePoints, pos, rot);
			if (pos <= options.loneBaseJumpPos && rot <= 5.0 * EIGEN_PI / 180.0)
			{
				event.detail += Format("; the other bases caught up with %s", ShortSerial(inconsistent[0]).c_str());
				if (event.decision == Decision::Corrected && event.source == "bases" && correctedLoneJump)
				{
					event.decision = Decision::Unchanged;
					event.universeDelta = Pose::Identity();
					event.detail += " (already corrected when it jumped)";
				}
				inconsistent.clear();
			}
		}
		else if (!inconsistent.empty() && event.bases.size() == 1 && event.bases[0].serial == inconsistent[0])
		{
			double pos, rot;
			Difference(baseDeltas[0] * loneJumpDelta, Pose::Identity(), basePoints, pos, rot);
			if (pos <= options.loneBaseJumpPos && rot <= 5.0 * EIGEN_PI / 180.0)
			{
				event.detail += Format("; %s moved back", ShortSerial(inconsistent[0]).c_str());
				inconsistent.clear();
			}
		}

		if (aloneJump)
		{
			inconsistent = { event.bases[0].serial };
			loneJumpDelta = baseDeltas[0];
			correctedLoneJump = event.decision == Decision::Corrected;
			event.detail += Format("; base %s jumped alone, base set inconsistent until the others follow", ShortSerial(event.bases[0].serial).c_str());
		}

		return event;
	}

	StartupCheck CompareBaseSets(const std::map<std::string, Pose> &saved, const std::map<std::string, Pose> &current)
	{
		StartupCheck check;
		std::vector<std::string> serials;
		for (const auto &kv : saved)
		{
			if (current.count(kv.first))
				serials.push_back(kv.first);
		}
		check.matched = (int)serials.size();
		if (serials.size() < 2)
		{
			check.decision = Decision::NoData;
			check.detail = Format("%d saved base station(s) present, need 2", check.matched);
			return check;
		}

		const double inlierPos = 0.25, inlierRot = 5.0 * EIGEN_PI / 180.0;
		std::vector<std::string> best;
		double bestResidual = std::numeric_limits<double>::infinity();
		for (const auto &seed : serials)
		{
			Pose hypothesis = current.at(seed) * saved.at(seed).inverse();
			std::vector<std::string> inliers;
			double residual = 0;
			for (const auto &serial : serials)
			{
				Pose predicted = hypothesis * saved.at(serial);
				double pos = (predicted.translation() - current.at(serial).translation()).norm();
				double rot = RotationAngle(predicted.linear() * current.at(serial).linear().transpose());
				if (pos <= inlierPos && rot <= inlierRot)
				{
					inliers.push_back(serial);
					residual += pos;
				}
			}
			if (inliers.size() > best.size() || (inliers.size() == best.size() && residual < bestResidual))
			{
				best = inliers;
				bestResidual = residual;
			}
		}

		check.inliers = (int)best.size();
		for (const auto &serial : serials)
		{
			if (std::find(best.begin(), best.end(), serial) == best.end())
				check.outliers.push_back(serial);
		}
		if (best.size() < 2 || best.size() * 2 < serials.size())
		{
			check.decision = Decision::Inconsistent;
			check.detail = Format("base stations moved differently (%d of %d agree)", check.inliers, check.matched);
			return check;
		}

		std::vector<Pose> from, to;
		Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
		for (const auto &serial : best)
		{
			from.push_back(saved.at(serial));
			to.push_back(current.at(serial));
			centroid += saved.at(serial).translation();
		}
		centroid /= (double)best.size();
		check.universeDelta = FitPairs(from, to);

		double move = (check.universeDelta * centroid - centroid).norm();
		double rot = RotationAngle(check.universeDelta.linear());
		if (move <= 0.10 && rot <= 2.0 * EIGEN_PI / 180.0)
		{
			check.decision = Decision::Unchanged;
			check.detail = Format("%d of %d base stations within %.1f cm / %.2f deg of the saved set", check.inliers, check.matched,
				move * 100.0, Deg(rot));
		}
		else
		{
			check.decision = Decision::Corrected;
			check.detail = Format("Lighthouse universe moved since the profile was saved: %d of %d bases agree on %s (%.1f cm at their centre)",
				check.inliers, check.matched, Describe(check.universeDelta).c_str(), move * 100.0);
		}
		if (!check.outliers.empty())
			check.detail += Format("; %d base(s) disagree", (int)check.outliers.size());
		return check;
	}
}
