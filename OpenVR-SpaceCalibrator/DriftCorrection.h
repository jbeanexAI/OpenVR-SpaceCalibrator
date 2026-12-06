#pragma once

#define EIGEN_MPL2_ONLY

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <string>

// Request handling for the drift monitor's control datagrams (JSON over UDP on 127.0.0.1:9966):
//
//   {"v":1,"type":"status"}
//   {"v":1,"type":"correct","id":1,"rotation":[qw,qx,qy,qz],"translation":[x,y,z],"blend_seconds":2.0,"reason":"..."}
//
// A correction is a delta in SteamVR's standing universe that is pre-multiplied into the calibration
// (new = delta * old), blended in over blend_seconds.
namespace drift
{
	using Quaternion = Eigen::Quaternion<double, Eigen::DontAlign>;
	using Pose = Eigen::Transform<double, 3, Eigen::Isometry, Eigen::DontAlign>;

	const int Port = 9966;
	const double MaxTranslation = 0.05;
	const double MaxRotation = 3.0 * EIGEN_PI / 180.0;
	const double MinInterval = 120.0;
	const double MaxBlendSeconds = 30.0;

	struct LastCorrection
	{
		long long id = 0;
		double acceptedAt = 0, appliedAt = 0;
		Quaternion rotation = Quaternion::Identity();
		Eigen::Vector3d translation = Eigen::Vector3d::Zero();
		double blendSeconds = 0;
		std::string reason;
		std::string state;
	};

	struct Status
	{
		bool calibrated = false;
		double calibrationChangedAt = 0;
		bool autoCorrect = true;
		bool lockEnabled = true;
		int lockEvents = 0;
		bool hasLastCorrection = false;
		LastCorrection last;
	};

	struct Request
	{
		std::string type;
		bool hasId = false;
		long long id = 0;
		Quaternion rotation = Quaternion::Identity();
		Eigen::Vector3d translation = Eigen::Vector3d::Zero();
		double blendSeconds = 2.0;
		std::string reason;
		std::string error;
	};

	Request ParseRequest(const std::string &datagram);

	// Every reason the correction has to be rejected, joined with "; ", or empty if it can be applied.
	std::string Check(const Request &request, const Status &status, double now, double lastAcceptedAt);

	std::string StatusReply(const Status &status);
	std::string CorrectReply(const Request &request, bool accepted, const std::string &error);
	std::string ErrorReply(const std::string &error);

	// The reply datagram for a request, given the current state. Sets `accepted` when a correction passed every check.
	std::string Handle(const Request &request, const Status &status, double now, double lastAcceptedAt, bool &accepted);

	double RotationAngle(const Quaternion &rotation);
	Pose ToPose(const Quaternion &rotation, const Eigen::Vector3d &translation);

	// Identity at fraction 0, delta at fraction 1.
	Pose Blend(const Pose &delta, double fraction);
}
