#include "stdafx.h"
#include "BodyTrackerLead.h"

#include <openvr.h>
#include <tlhelp32.h>

namespace
{
	LeadStatus status;
	double lastRefresh = -10;

	double ReadMs(const char *key)
	{
		vr::EVRSettingsError err = vr::VRSettingsError_None;
		float value = vr::VRSettings()->GetFloat(lead::Section, key, &err);
		return err == vr::VRSettingsError_None ? lead::ClampMs(value) : 0.0;
	}

	std::string ReadString(const char *section, const std::string &key)
	{
		char value[512] = "";
		vr::EVRSettingsError err = vr::VRSettingsError_None;
		vr::VRSettings()->GetString(section, key.c_str(), value, sizeof value, &err);
		return err == vr::VRSettingsError_None ? value : "";
	}

	std::string DeviceString(uint32_t id, vr::ETrackedDeviceProperty prop)
	{
		char value[vr::k_unMaxPropertyStringSize] = "";
		vr::ETrackedPropertyError err = vr::TrackedProp_Success;
		vr::VRSystem()->GetStringTrackedDeviceProperty(id, prop, value, sizeof value, &err);
		return err == vr::TrackedProp_Success ? value : "";
	}

	bool IsVrServer(DWORD pid)
	{
		HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
		if (snapshot == INVALID_HANDLE_VALUE)
			return false;
		PROCESSENTRY32W entry;
		entry.dwSize = sizeof entry;
		bool found = false;
		for (BOOL ok = Process32FirstW(snapshot, &entry); ok && !found; ok = Process32NextW(snapshot, &entry))
			found = entry.th32ProcessID == pid && _wcsicmp(entry.szExeFile, L"vrserver.exe") == 0;
		CloseHandle(snapshot);
		return found;
	}

	// The driver writes its build, status and vrserver's process id when it starts; an id that isn't the running
	// vrserver means the values are left over from a session that ran this driver.
	std::string DriverText(bool &active)
	{
		active = false;
		vr::EVRSettingsError err = vr::VRSettingsError_None;
		int32_t pid = vr::VRSettings()->GetInt32(lead::Section, lead::DriverPidKey, &err);
		if (err != vr::VRSettingsError_None || pid <= 0 || !IsVrServer((DWORD)pid))
			return "SteamVR isn't running the jb-lock driver (probably Steam's), so these settings have no effect. See JB-LOCK.md.";

		std::string build = ReadString(lead::Section, lead::DriverBuildKey);
		std::string state = ReadString(lead::Section, lead::DriverStatusKey);
		if (state == "active")
		{
			active = true;
			return "Applied by the jb-lock driver " + build + ".";
		}
		return "jb-lock driver " + build + ": " + state;
	}

	void UpdateTrackerLeads()
	{
		for (auto &tracker : status.trackers)
			tracker.leadMs = lead::LeadMs(tracker.group, status.leads);
	}
}

const LeadStatus &LeadRefresh(double time)
{
	if (time - lastRefresh < 1.0 || !vr::VRSystem() || !vr::VRSettings())
		return status;
	lastRefresh = time;

	status.leads.waistMs = ReadMs(lead::WaistKey);
	status.leads.feetMs = ReadMs(lead::FeetKey);
	status.leads.otherMs = ReadMs(lead::OtherKey);

	status.trackers.clear();
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
	{
		auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
		if (deviceClass == vr::TrackedDeviceClass_Invalid)
			continue;
		if (!lead::IsBodyTracker((int32_t)deviceClass, DeviceString(id, vr::Prop_TrackingSystemName_String)))
			continue;

		LeadTracker tracker;
		tracker.serial = DeviceString(id, vr::Prop_SerialNumber_String);
		tracker.role = ReadString(lead::TrackersSection, lead::RoleKey(DeviceString(id, vr::Prop_RegisteredDeviceType_String), tracker.serial));
		tracker.group = lead::GroupForRole(tracker.role);
		status.trackers.push_back(tracker);
	}
	UpdateTrackerLeads();

	status.driver = DriverText(status.driverActive);
	return status;
}

void LeadSet(lead::Group group, double ms)
{
	ms = lead::ClampMs(ms);
	const char *key = lead::OtherKey;
	if (group == lead::Group::Waist)
	{
		key = lead::WaistKey;
		status.leads.waistMs = ms;
	}
	else if (group == lead::Group::Feet)
	{
		key = lead::FeetKey;
		status.leads.feetMs = ms;
	}
	else
	{
		status.leads.otherMs = ms;
	}
	vr::VRSettings()->SetFloat(lead::Section, key, (float)ms);
	UpdateTrackerLeads();
}
