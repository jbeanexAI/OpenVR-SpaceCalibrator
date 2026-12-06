#include "DriftCorrection.h"

#include <picojson.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace drift
{
	namespace
	{
		std::string Quote(const std::string &text)
		{
			std::string out = "\"";
			for (unsigned char c : text)
			{
				switch (c)
				{
				case '"': out += "\\\""; break;
				case '\\': out += "\\\\"; break;
				case '\n': out += "\\n"; break;
				case '\r': out += "\\r"; break;
				case '\t': out += "\\t"; break;
				default:
					if (c < 0x20)
					{
						char buf[8];
						snprintf(buf, sizeof buf, "\\u%04x", c);
						out += buf;
					}
					else
					{
						out += (char)c;
					}
				}
			}
			return out + "\"";
		}

		std::string Number(double value, int decimals)
		{
			char buf[64];
			snprintf(buf, sizeof buf, "%.*f", decimals, value);
			return buf;
		}

		const char *Bool(bool value)
		{
			return value ? "true" : "false";
		}

		bool ReadNumbers(const picojson::value &value, size_t count, double *out)
		{
			if (!value.is<picojson::array>())
				return false;
			const auto &arr = value.get<picojson::array>();
			if (arr.size() != count)
				return false;
			for (size_t i = 0; i < count; i++)
			{
				if (!arr[i].is<double>() || !std::isfinite(arr[i].get<double>()))
					return false;
				out[i] = arr[i].get<double>();
			}
			return true;
		}

		std::string LastCorrectionJson(const Status &status)
		{
			if (!status.hasLastCorrection)
				return "null";
			const auto &c = status.last;
			return std::string("{\"id\":") + std::to_string(c.id) +
				",\"state\":" + Quote(c.state) +
				",\"accepted_at\":" + Number(c.acceptedAt, 3) +
				",\"applied_at\":" + (c.appliedAt > 0 ? Number(c.appliedAt, 3) : std::string("null")) +
				",\"rotation\":[" + Number(c.rotation.w(), 9) + "," + Number(c.rotation.x(), 9) + "," +
				Number(c.rotation.y(), 9) + "," + Number(c.rotation.z(), 9) + "]" +
				",\"translation\":[" + Number(c.translation.x(), 6) + "," + Number(c.translation.y(), 6) + "," +
				Number(c.translation.z(), 6) + "]" +
				",\"blend_seconds\":" + Number(c.blendSeconds, 3) +
				",\"reason\":" + Quote(c.reason) + "}";
		}
	}

	double RotationAngle(const Quaternion &rotation)
	{
		Quaternion q = rotation.normalized();
		return 2.0 * std::atan2(q.vec().norm(), std::abs(q.w()));
	}

	Pose ToPose(const Quaternion &rotation, const Eigen::Vector3d &translation)
	{
		Pose pose = Pose::Identity();
		pose.linear() = rotation.normalized().toRotationMatrix();
		pose.translation() = translation;
		return pose;
	}

	Pose Blend(const Pose &delta, double fraction)
	{
		fraction = std::max(0.0, std::min(1.0, fraction));
		Quaternion full(Eigen::Matrix3d(delta.linear()));
		Quaternion part = Quaternion::Identity().slerp(fraction, full);
		return ToPose(part, delta.translation() * fraction);
	}

	Request ParseRequest(const std::string &datagram)
	{
		Request request;
		picojson::value root;
		std::string err = picojson::parse(root, datagram);
		if (!err.empty())
		{
			request.error = "bad request: invalid JSON";
			return request;
		}
		if (!root.is<picojson::object>())
		{
			request.error = "bad request: expected a JSON object";
			return request;
		}
		auto &obj = root.get<picojson::object>();

		if (obj["type"].is<std::string>())
			request.type = obj["type"].get<std::string>();

		const auto &id = obj["id"];
		if (id.is<double>())
		{
			double value = id.get<double>();
			if (std::isfinite(value) && value == std::floor(value) && std::abs(value) < 9007199254740992.0)
			{
				request.hasId = true;
				request.id = (long long)value;
			}
		}

		const auto &v = obj["v"];
		if (!v.is<double>() || v.get<double>() != 1.0)
		{
			request.error = "unsupported version, expected \"v\":1";
			return request;
		}
		if (request.type.empty())
		{
			request.error = "bad request: missing \"type\"";
			return request;
		}
		if (request.type == "status")
			return request;
		if (request.type != "correct")
		{
			request.error = "unknown type \"" + request.type + "\"";
			return request;
		}

		if (!request.hasId)
		{
			request.error = "bad request: \"id\" must be an integer";
			return request;
		}

		double q[4];
		if (!ReadNumbers(obj["rotation"], 4, q))
		{
			request.error = "bad request: \"rotation\" must be [qw,qx,qy,qz]";
			return request;
		}
		double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
		if (std::abs(norm - 1.0) > 0.01)
		{
			request.error = "bad request: \"rotation\" is not a unit quaternion";
			return request;
		}
		request.rotation = Quaternion(q[0], q[1], q[2], q[3]).normalized();

		double t[3];
		if (!ReadNumbers(obj["translation"], 3, t))
		{
			request.error = "bad request: \"translation\" must be [x,y,z] in metres";
			return request;
		}
		request.translation = Eigen::Vector3d(t[0], t[1], t[2]);

		const auto &blend = obj["blend_seconds"];
		if (!blend.is<picojson::null>())
		{
			if (!blend.is<double>() || !std::isfinite(blend.get<double>()) || blend.get<double>() < 0 || blend.get<double>() > MaxBlendSeconds)
			{
				request.error = "bad request: \"blend_seconds\" must be between 0 and 30";
				return request;
			}
			request.blendSeconds = blend.get<double>();
		}

		const auto &reason = obj["reason"];
		if (reason.is<std::string>())
			request.reason = reason.get<std::string>().substr(0, 200);

		return request;
	}

	std::string Check(const Request &request, const Status &status, double now, double lastAcceptedAt)
	{
		std::vector<std::string> reasons;
		char buf[160];

		if (!status.calibrated)
			reasons.push_back("not calibrated");
		if (!status.autoCorrect)
			reasons.push_back("drift-monitor corrections are turned off");

		double translation = request.translation.norm();
		if (translation > MaxTranslation + 1e-9)
		{
			snprintf(buf, sizeof buf, "translation %.2f cm is over the 5 cm limit", translation * 100.0);
			reasons.push_back(buf);
		}

		double rotation = RotationAngle(request.rotation);
		if (rotation > MaxRotation + 1e-9)
		{
			snprintf(buf, sizeof buf, "rotation %.2f deg is over the 3 deg limit", (double)(rotation * 180.0 / EIGEN_PI));
			reasons.push_back(buf);
		}

		if (lastAcceptedAt > 0 && now - lastAcceptedAt < MinInterval)
		{
			snprintf(buf, sizeof buf, "%.0f s since the last accepted correction, need 120 s", std::max(0.0, now - lastAcceptedAt));
			reasons.push_back(buf);
		}

		std::string joined;
		for (const auto &reason : reasons)
			joined += (joined.empty() ? "" : "; ") + reason;
		return joined;
	}

	std::string StatusReply(const Status &status)
	{
		return std::string("{\"v\":1,\"type\":\"status\",\"calibrated\":") + Bool(status.calibrated) +
			",\"calibration_changed_at\":" + std::to_string((long long)std::floor(status.calibrationChangedAt)) +
			",\"auto_correct\":" + Bool(status.autoCorrect) +
			",\"lock\":{\"enabled\":" + Bool(status.lockEnabled) + ",\"events\":" + std::to_string(status.lockEvents) + "}" +
			",\"last_correction\":" + LastCorrectionJson(status) + "}";
	}

	std::string CorrectReply(const Request &request, bool accepted, const std::string &error)
	{
		return std::string("{\"v\":1,\"type\":\"correct\",\"id\":") + (request.hasId ? std::to_string(request.id) : std::string("null")) +
			",\"accepted\":" + Bool(accepted) +
			",\"error\":" + (error.empty() ? std::string("null") : Quote(error)) + "}";
	}

	std::string ErrorReply(const std::string &error)
	{
		return "{\"v\":1,\"type\":\"error\",\"error\":" + Quote(error) + "}";
	}

	std::string Handle(const Request &request, const Status &status, double now, double lastAcceptedAt, bool &accepted)
	{
		accepted = false;
		if (request.type == "correct")
		{
			if (!request.error.empty())
				return CorrectReply(request, false, request.error);
			std::string error = Check(request, status, now, lastAcceptedAt);
			accepted = error.empty();
			return CorrectReply(request, accepted, error);
		}
		if (request.type == "status" && request.error.empty())
			return StatusReply(status);
		return ErrorReply(request.error.empty() ? "bad request" : request.error);
	}
}
