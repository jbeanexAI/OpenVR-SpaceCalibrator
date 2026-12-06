#pragma once

#define EIGEN_MPL2_ONLY

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <deque>
#include <map>
#include <string>
#include <vector>

// Keeps Lighthouse devices fixed in the reference space when SteamVR re-levels or re-solves the Lighthouse universe.
//
// Base station poses are exactly constant between universe solves, so a change in any of them marks an event. What
// moved is measured on the tracked devices themselves: recordings show that devices don't move at all when a single
// base is refined, and that at a re-level they jump by one rigid transform that the base stations' own deltas don't
// predict well. The base stations' consensus transform is only used when no device can be measured.
//
// All poses are raw driver world poses (before Space Calibrator's transform). A correction `universeDelta` satisfies
// raw_after = universeDelta * raw_before, so the calibration becomes calibration * universeDelta.inverse().
namespace lock
{
	using Pose = Eigen::Transform<double, 3, Eigen::Isometry, Eigen::DontAlign>;

	enum class DeviceKind
	{
		Ignored,
		BaseStation,
		Tracked,
	};

	struct PoseSample
	{
		int device = -1;
		double time = 0;
		Pose pose = Pose::Identity();
		bool valid = false;
	};

	enum class Decision
	{
		Unchanged,
		Corrected,
		Inconsistent,
		NoData,
	};

	const char *DecisionName(Decision decision);

	struct BaseChange
	{
		std::string serial;
		Pose before, after;
	};

	struct DeviceMeasurement
	{
		int device = -1;
		std::string serial;
		bool usable = false;
		bool jumped = false;
		Pose before = Pose::Identity();
		Pose jump = Pose::Identity();
		double noisePos = 0, noiseRot = 0;
		std::string why;
	};

	struct Event
	{
		double time = 0, lastChange = 0;
		Decision decision = Decision::NoData;
		std::string source;
		Pose universeDelta = Pose::Identity();
		std::vector<BaseChange> bases;
		int basesKnown = 0;
		std::vector<DeviceMeasurement> devices;
		int devicesAgreeing = 0;
		std::string detail;
	};

	struct Options
	{
		double preWindow = 1.0;
		double postWindow = 0.3;
		double mergeWindow = 0.1;
		double slack = 0.02;
		double maxGap = 0.25;
		double minSpacing = 0.008;
		int maxSteps = 5;
		double maxStepSpread = 0.1;
		double maxNoisePos = 0.002;
		double maxNoiseRot = 0.3 * EIGEN_PI / 180.0;
		double minJumpPos = 0.003;
		double minJumpRot = 0.15 * EIGEN_PI / 180.0;
		double noiseFactor = 6.0;
		double deviceAgreePos = 0.005;
		double deviceAgreeRot = 0.3 * EIGEN_PI / 180.0;
		double baseAgreePos = 0.01;
		double baseAgreeRot = 0.3 * EIGEN_PI / 180.0;
		double loneBaseJumpPos = 0.3;
		double loneBaseJumpRot = 10.0 * EIGEN_PI / 180.0;
		double history = 4.0;
	};

	class BaseStationLock
	{
	public:
		explicit BaseStationLock(Options options = Options()) : options(options) { }

		void SetDevice(int id, DeviceKind kind, const std::string &serial);
		void ForgetDevices();
		void Push(const PoseSample &sample);

		// Events whose observation window ended before `now`, oldest first.
		std::vector<Event> Poll(double now);

		std::map<std::string, Pose> BasePoses() const;
		bool HasBasePose(const std::string &serial) const;

		// Base stations that jumped alone by a large amount and haven't been matched by the others yet.
		const std::vector<std::string> &InconsistentBases() const { return inconsistent; }

		const Options &GetOptions() const { return options; }

	private:
		struct DeviceInfo
		{
			DeviceKind kind = DeviceKind::Ignored;
			std::string serial;
		};

		struct Pending
		{
			double first = 0, last = 0;
			std::map<std::string, BaseChange> bases;
		};

		Options options;
		std::map<int, DeviceInfo> devices;
		std::map<std::string, Pose> basePoses;
		std::map<int, std::deque<PoseSample>> history;
		std::vector<Pending> pending;
		double latest = 0;

		std::vector<std::string> inconsistent;
		Pose loneJumpDelta = Pose::Identity();
		bool correctedLoneJump = false;

		DeviceMeasurement Measure(int device, const Pending &event, double end) const;
		Event Resolve(const Pending &event, double end);
		void TrimHistory();
	};

	struct StartupCheck
	{
		Decision decision = Decision::NoData;
		Pose universeDelta = Pose::Identity();
		int matched = 0, inliers = 0;
		std::vector<std::string> outliers;
		std::string detail;
	};

	// Compares base station poses saved with the profile to the current ones. A universe change since the profile was
	// saved shows up as one rigid transform shared by most base stations.
	StartupCheck CompareBaseSets(const std::map<std::string, Pose> &saved, const std::map<std::string, Pose> &current);

	double RotationAngle(const Eigen::Matrix3d &rotation);
	Pose FitRigid(const std::vector<Eigen::Vector3d> &from, const std::vector<Eigen::Vector3d> &to);
	std::vector<Eigen::Vector3d> PosePoints(const Pose &pose);
	std::string Describe(const Pose &delta);
}
