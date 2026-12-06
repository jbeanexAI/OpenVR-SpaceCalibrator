#pragma once

#include <cmath>
#include <cstdint>
#include <string>

// Body tracker lead: Lighthouse body trackers are reported a little ahead in time (by making SteamVR extrapolate
// them further) so they line up with a headset pose that the streaming runtime already predicts to display time.
// Shared by the driver, which applies it, and the app, which edits the settings; free of OpenVR types for testing.
namespace lead
{
	// IVRSettings section written by the app and read by the driver, so the IPC protocol stays unchanged.
	const char *const Section = "jb_spacecal";
	const char *const WaistKey = "tracker_lead_waist_ms";
	const char *const FeetKey = "tracker_lead_feet_ms";
	const char *const OtherKey = "tracker_lead_other_ms";
	const char *const DriverBuildKey = "driver_build";
	const char *const DriverPidKey = "driver_pid";
	const char *const DriverStatusKey = "driver_status";

	// SteamVR's tracker role assignments in steamvr.vrsettings.
	const char *const TrackersSection = "trackers";

	const double MaxLeadMs = 150.0;
	const double MaxSpeed = 10.0;
	const double MaxAngularSpeed = 40.0;
	const int32_t DeviceClassGenericTracker = 3;

	enum class Group
	{
		None,
		Waist,
		Feet,
		Other,
	};

	inline const char *GroupName(Group group)
	{
		switch (group)
		{
		case Group::Waist: return "waist";
		case Group::Feet: return "feet";
		case Group::Other: return "other";
		default: return "none";
		}
	}

	// Unassigned trackers count as "other"; roles that aren't worn on the body (held in hand, camera, keyboard,
	// disabled) and roles this build doesn't know get no lead.
	inline Group GroupForRole(const std::string &role)
	{
		if (role.empty())
			return Group::Other;
		if (role == "TrackerRole_Waist")
			return Group::Waist;
		if (role == "TrackerRole_LeftFoot" || role == "TrackerRole_RightFoot" || role == "TrackerRole_LeftAnkle" || role == "TrackerRole_RightAnkle")
			return Group::Feet;

		static const char *const other[] = {
			"TrackerRole_Chest", "TrackerRole_LeftShoulder", "TrackerRole_RightShoulder", "TrackerRole_LeftElbow",
			"TrackerRole_RightElbow", "TrackerRole_LeftKnee", "TrackerRole_RightKnee", "TrackerRole_LeftWrist",
			"TrackerRole_RightWrist",
		};
		for (const char *name : other)
		{
			if (role == name)
				return Group::Other;
		}
		return Group::None;
	}

	// The tracker's key in the "trackers" section: "/devices/" + Prop_RegisteredDeviceType_String,
	// e.g. "/devices/htc/vive_trackerLHR-XXXXXXXX".
	inline std::string RoleKey(const std::string &registeredDeviceType, const std::string &serial)
	{
		if (!registeredDeviceType.empty())
			return "/devices/" + registeredDeviceType;
		return "/devices/htc/vive_tracker" + serial;
	}

	inline bool IsBodyTracker(int32_t deviceClass, const std::string &trackingSystem)
	{
		return deviceClass == DeviceClassGenericTracker && trackingSystem == "lighthouse";
	}

	struct Leads
	{
		double waistMs = 0, feetMs = 0, otherMs = 0;
	};

	inline double ClampMs(double ms)
	{
		if (!std::isfinite(ms) || ms <= 0)
			return 0;
		return ms > MaxLeadMs ? MaxLeadMs : ms;
	}

	inline double LeadMs(Group group, const Leads &leads)
	{
		switch (group)
		{
		case Group::Waist: return ClampMs(leads.waistMs);
		case Group::Feet: return ClampMs(leads.feetMs);
		case Group::Other: return ClampMs(leads.otherMs);
		default: return 0;
		}
	}

	struct PoseState
	{
		double poseTimeOffset = 0;
		double velocity[3] = { 0, 0, 0 };
		double angularVelocity[3] = { 0, 0, 0 };
		bool poseIsValid = false;
		bool deviceIsConnected = false;
		bool trackingOk = false;
	};

	inline bool VelocitiesUsable(const PoseState &state)
	{
		double speed = 0, angular = 0;
		for (int i = 0; i < 3; i++)
		{
			if (!std::isfinite(state.velocity[i]) || !std::isfinite(state.angularVelocity[i]))
				return false;
			speed += state.velocity[i] * state.velocity[i];
			angular += state.angularVelocity[i] * state.angularVelocity[i];
		}
		return speed <= MaxSpeed * MaxSpeed && angular <= MaxAngularSpeed * MaxAngularSpeed;
	}

	// The poseTimeOffset to report. A pose that claims to be `leadSeconds` older gets extrapolated that much further.
	inline double ApplyLead(const PoseState &state, double leadSeconds)
	{
		if (!(leadSeconds > 0) || !state.poseIsValid || !state.deviceIsConnected || !state.trackingOk || !VelocitiesUsable(state))
			return state.poseTimeOffset;
		double maxSeconds = MaxLeadMs / 1000.0;
		return state.poseTimeOffset - (leadSeconds > maxSeconds ? maxSeconds : leadSeconds);
	}
}
