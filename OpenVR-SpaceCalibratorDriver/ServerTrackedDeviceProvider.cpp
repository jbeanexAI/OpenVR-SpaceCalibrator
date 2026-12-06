#include "ServerTrackedDeviceProvider.h"
#include "Logging.h"
#include "InterfaceHookInjector.h"
#include "IsometryTransform.h"
#include "../TrackerLead.h"
#include "../Version.h"

#include <psapi.h>
#include <random>

static_assert(lead::DeviceClassGenericTracker == vr::TrackedDeviceClass_GenericTracker, "tracker class mismatch");

namespace {
	// Path of another Space Calibrator driver DLL loaded into this process, or empty.
	std::string OtherDriverModule()
	{
		static const int marker = 0;
		HMODULE self = nullptr;
		GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
			reinterpret_cast<LPCWSTR>(&marker), &self);

		HMODULE modules[1024];
		DWORD needed = 0;
		if (!EnumProcessModules(GetCurrentProcess(), modules, sizeof modules, &needed))
			return "";

		DWORD count = needed / sizeof(HMODULE);
		for (DWORD i = 0; i < count && i < 1024; i++)
		{
			if (modules[i] == self)
				continue;
			char path[MAX_PATH];
			if (!GetModuleFileNameA(modules[i], path, MAX_PATH))
				continue;
			const char *name = strrchr(path, '\\');
			if (_stricmp(name ? name + 1 : path, "driver_01spacecalibrator.dll") == 0)
				return path;
		}
		return "";
	}

	double ReadLeadMs(const char *key)
	{
		vr::EVRSettingsError err = vr::VRSettingsError_None;
		float value = vr::VRSettings()->GetFloat(lead::Section, key, &err);
		return err == vr::VRSettingsError_None ? value : 0.0;
	}

	std::string ReadRole(const std::string &key)
	{
		char role[128] = "";
		vr::EVRSettingsError err = vr::VRSettingsError_None;
		vr::VRSettings()->GetString(lead::TrackersSection, key.c_str(), role, sizeof role, &err);
		return err == vr::VRSettingsError_None ? role : "";
	}
}

vr::EVRInitError ServerTrackedDeviceProvider::Init(vr::IVRDriverContext *pDriverContext)
{
	TRACE("ServerTrackedDeviceProvider::Init()");
	VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

	for (auto &leadSeconds : trackerLead)
		leadSeconds.store(0.0);

	std::string other = OtherDriverModule();
	if (!other.empty())
	{
		// That driver already hooks pose updates and owns the IPC pipe and shared memory; hooking again would hand it
		// poses this driver had already transformed.
		passive = true;
		LOG("Another Space Calibrator driver is already loaded from %s; this one stays inactive", other.c_str());
		WriteStatus(("inactive: another Space Calibrator driver was loaded first from " + other).c_str());
		return vr::VRInitError_None;
	}

	memset(transforms, 0, vr::k_unMaxTrackedDeviceCount * sizeof DeviceTransform);
	memset(&alignmentSpeedParams, 0, sizeof alignmentSpeedParams);

	alignmentSpeedParams.thr_rot_tiny = 0.1f * (EIGEN_PI / 180.0f);
	alignmentSpeedParams.thr_rot_small = 1.0f * (EIGEN_PI / 180.0f);
	alignmentSpeedParams.thr_rot_large = 5.0f * (EIGEN_PI / 180.0f);

	alignmentSpeedParams.thr_trans_tiny = 0.1f / 1000.0; // mm
	alignmentSpeedParams.thr_trans_small = 1.0f / 1000.0; // mm
	alignmentSpeedParams.thr_trans_large = 20.0f / 1000.0; // mm
	
	alignmentSpeedParams.align_speed_tiny = 0.05f;
	alignmentSpeedParams.align_speed_small = 0.2f;
	alignmentSpeedParams.align_speed_large = 2.0f;

	InjectHooks(this, pDriverContext);
	server.Run();
	shmem.Create(OPENVR_SPACECALIBRATOR_SHMEM_NAME);

	debugTransform = Eigen::Vector3d::Zero();
	debugRotation = Eigen::Quaterniond::Identity();

	WriteStatus("active");
	return vr::VRInitError_None;
}

void ServerTrackedDeviceProvider::RunFrame()
{
	ULONGLONG now = GetTickCount64();
	if (now < nextRefresh)
		return;
	nextRefresh = now + 1000;

	if (passive)
		return;
	RefreshTrackerLeads();
	CheckForOtherDriver();
}

void ServerTrackedDeviceProvider::WriteStatus(const char *status)
{
	vr::VRSettings()->SetString(lead::Section, lead::DriverBuildKey, SPACECAL_VERSION_STRING " (" SPACECAL_BUILD_ID ")");
	vr::VRSettings()->SetInt32(lead::Section, lead::DriverPidKey, (int32_t)GetCurrentProcessId());
	vr::VRSettings()->SetString(lead::Section, lead::DriverStatusKey, status);
}

void ServerTrackedDeviceProvider::CheckForOtherDriver()
{
	std::string other = OtherDriverModule();
	if (other == conflict)
		return;
	conflict = other;
	if (other.empty())
	{
		WriteStatus("active");
		return;
	}
	LOG("Another Space Calibrator driver was loaded after this one from %s; poses may be transformed twice", other.c_str());
	WriteStatus(("conflict: another Space Calibrator driver is also loaded from " + other).c_str());
}

void ServerTrackedDeviceProvider::RefreshTrackerLeads()
{
	lead::Leads leads;
	leads.waistMs = ReadLeadMs(lead::WaistKey);
	leads.feetMs = ReadLeadMs(lead::FeetKey);
	leads.otherMs = ReadLeadMs(lead::OtherKey);

	char buf[256];
	snprintf(buf, sizeof buf, "waist %.0f ms, feet %.0f ms, other %.0f ms", lead::ClampMs(leads.waistMs), lead::ClampMs(leads.feetMs),
		lead::ClampMs(leads.otherMs));
	std::string summary = buf;

	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; id++)
	{
		double seconds = 0;
		auto container = vr::VRProperties()->TrackedDeviceToPropertyContainer(id);
		vr::ETrackedPropertyError err = vr::TrackedProp_Success;
		int32_t deviceClass = container == vr::k_ulInvalidPropertyContainer ? 0
			: vr::VRProperties()->GetInt32Property(container, vr::Prop_DeviceClass_Int32, &err);
		if (container != vr::k_ulInvalidPropertyContainer && err == vr::TrackedProp_Success)
		{
			std::string system = vr::VRProperties()->GetStringProperty(container, vr::Prop_TrackingSystemName_String, &err);
			if (lead::IsBodyTracker(deviceClass, system))
			{
				std::string type = vr::VRProperties()->GetStringProperty(container, vr::Prop_RegisteredDeviceType_String, &err);
				std::string serial = vr::VRProperties()->GetStringProperty(container, vr::Prop_SerialNumber_String, &err);
				std::string role = ReadRole(lead::RoleKey(type, serial));
				double ms = lead::LeadMs(lead::GroupForRole(role), leads);
				seconds = ms / 1000.0;
				snprintf(buf, sizeof buf, "; %s %s %.0f ms", serial.c_str(), role.empty() ? "(no role)" : role.c_str(), ms);
				summary += buf;
			}
		}
		trackerLead[id].store(seconds);
	}

	if (summary != leadSummary)
	{
		leadSummary = summary;
		LOG("Body tracker lead: %s", summary.c_str());
	}
}

void ServerTrackedDeviceProvider::Cleanup()
{
	TRACE("ServerTrackedDeviceProvider::Cleanup()");
	server.Stop();
	shmem.Close();
	DisableHooks();
	VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

namespace {


	vr::HmdQuaternion_t convert(const Eigen::Quaterniond& q) {
		vr::HmdQuaternion_t result;
		result.w = q.w();
		result.x = q.x();
		result.y = q.y();
		result.z = q.z();
		return result;
	}

	vr::HmdVector3_t convert(const Eigen::Vector3d& v) {
		vr::HmdVector3_t result;
		result.v[0] = (float) v.x();
		result.v[1] = (float) v.y();
		result.v[2] = (float) v.z();
		return result;
	}

	Eigen::Quaterniond convert(const vr::HmdQuaternion_t& q) {
		return Eigen::Quaterniond(q.w, q.x, q.y, q.z);
	}

	Eigen::Vector3d convert(const vr::HmdVector3d_t& v) {
		return Eigen::Vector3d(v.v[0], v.v[1], v.v[2]);
	}

	Eigen::Vector3d convert(const double* arr) {
		return Eigen::Vector3d(arr[0], arr[1], arr[2]);
	}

	IsoTransform toIsoWorldTransform(const vr::DriverPose_t& pose) {
		Eigen::Quaterniond rot(pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z);
		Eigen::Vector3d trans(pose.vecWorldFromDriverTranslation[0], pose.vecWorldFromDriverTranslation[1], pose.vecWorldFromDriverTranslation[2]);

		return IsoTransform(rot, trans);
	}

	IsoTransform toIsoPose(const vr::DriverPose_t& pose) {
		auto worldXform = toIsoWorldTransform(pose);

		Eigen::Quaterniond rot(pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z);
		Eigen::Vector3d trans(pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2]);

		return worldXform * IsoTransform(rot, trans);
	}
}


/**
 * This function heuristically evaluates the amount of drift between the src and target playspace transforms,
 * evaluated centered on the `pose` device transform. This is then used to control the speed of realignment.
 */
ServerTrackedDeviceProvider::DeltaSize ServerTrackedDeviceProvider::GetTransformDeltaSize(
	DeltaSize prior_delta,
	const IsoTransform& deviceWorldPose,
	const IsoTransform& src,
	const IsoTransform& target
) const {
	const auto src_pose = src * deviceWorldPose;
	const auto target_pose = target * deviceWorldPose;

	const auto trans_delta = (src_pose.translation - target_pose.translation).squaredNorm();
	const auto rot_delta = src_pose.rotation.angularDistance(target_pose.rotation);

	DeltaSize trans_level, rot_level;

	if (trans_delta > alignmentSpeedParams.thr_trans_large) trans_level = DeltaSize::LARGE;
	else if (trans_delta > alignmentSpeedParams.thr_trans_small) trans_level = DeltaSize::SMALL;
	else trans_level = DeltaSize::TINY;

	if (rot_delta > alignmentSpeedParams.thr_rot_large) rot_level = DeltaSize::LARGE;
	else if (rot_delta > alignmentSpeedParams.thr_rot_small) rot_level = DeltaSize::SMALL;
	else rot_level = DeltaSize::TINY;

	if (trans_level == DeltaSize::TINY && rot_level == DeltaSize::TINY) return DeltaSize::TINY;
	else return max(prior_delta, max(trans_level, rot_level));
}

double ServerTrackedDeviceProvider::GetTransformRate(DeltaSize delta) const {
	switch (delta) {
	case DeltaSize::TINY: return alignmentSpeedParams.align_speed_tiny;
	case DeltaSize::SMALL: return alignmentSpeedParams.align_speed_small;
	default: return alignmentSpeedParams.align_speed_large;
	}
}

/**
 * Smoothly interpolates the device active transform towards the target transform.
 */
void ServerTrackedDeviceProvider::BlendTransform(DeviceTransform& device, const IsoTransform &deviceWorldPose) const {
	LARGE_INTEGER timestamp, freq;
	QueryPerformanceCounter(&timestamp);
	QueryPerformanceFrequency(&freq);

	double lerp = (timestamp.QuadPart - device.lastPoll.QuadPart) / (double)freq.QuadPart;
	device.lastPoll = timestamp;
	
	lerp *= GetTransformRate(device.currentRate);
	if (lerp > 1.0)
		lerp = 1.0;
	if (lerp < 0 || isnan(lerp))
		lerp = 0;

	device.transform = device.transform.interpolateAround(lerp, device.targetTransform, deviceWorldPose.translation);
}

void ServerTrackedDeviceProvider::ApplyTransform(DeviceTransform& device, vr::DriverPose_t& devicePose) const {
	auto deviceWorldTransform = toIsoWorldTransform(devicePose);
	deviceWorldTransform = device.transform * deviceWorldTransform;
	devicePose.vecWorldFromDriverTranslation[0] = deviceWorldTransform.translation(0);
	devicePose.vecWorldFromDriverTranslation[1] = deviceWorldTransform.translation(1);
	devicePose.vecWorldFromDriverTranslation[2] = deviceWorldTransform.translation(2);
	devicePose.qWorldFromDriverRotation = convert(deviceWorldTransform.rotation);
}


inline vr::HmdQuaternion_t operator*(const vr::HmdQuaternion_t &lhs, const vr::HmdQuaternion_t &rhs) {
	return {
		(lhs.w * rhs.w) - (lhs.x * rhs.x) - (lhs.y * rhs.y) - (lhs.z * rhs.z),
		(lhs.w * rhs.x) + (lhs.x * rhs.w) + (lhs.y * rhs.z) - (lhs.z * rhs.y),
		(lhs.w * rhs.y) + (lhs.y * rhs.w) + (lhs.z * rhs.x) - (lhs.x * rhs.z),
		(lhs.w * rhs.z) + (lhs.z * rhs.w) + (lhs.x * rhs.y) - (lhs.y * rhs.x)
	};
}

inline vr::HmdVector3d_t quaternionRotateVector(const vr::HmdQuaternion_t& quat, const double(&vector)[3]) {
	vr::HmdQuaternion_t vectorQuat = { 0.0, vector[0], vector[1] , vector[2] };
	vr::HmdQuaternion_t conjugate = { quat.w, -quat.x, -quat.y, -quat.z };
	auto rotatedVectorQuat = quat * vectorQuat * conjugate;
	return { rotatedVectorQuat.x, rotatedVectorQuat.y, rotatedVectorQuat.z };
}

void ServerTrackedDeviceProvider::SetDeviceTransform(const protocol::SetDeviceTransform& newTransform)
{
	auto &tf = transforms[newTransform.openVRID];
	tf.enabled = newTransform.enabled;

	if (newTransform.updateTranslation) {
		tf.targetTransform.translation = convert(newTransform.translation);
		if (!newTransform.lerp) {
			tf.transform.translation = tf.targetTransform.translation;
		}
	}

	if (newTransform.updateRotation) {
		tf.targetTransform.rotation = convert(newTransform.rotation);

		if (!newTransform.lerp) {
			tf.transform.rotation = tf.targetTransform.rotation;
		}
	}

	if (newTransform.updateScale)
		tf.scale = newTransform.scale;

	tf.quash = newTransform.quash;
}

bool ServerTrackedDeviceProvider::HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t &pose)
{
	// Apply debug pose before anything else
	if (openVRID > 0) {
		auto dbgPos = convert(pose.vecPosition) + debugTransform;
		auto dbgRot = convert(pose.qRotation) * debugRotation;
		pose.qRotation = convert(dbgRot);
		pose.vecPosition[0] = dbgPos(0);
		pose.vecPosition[1] = dbgPos(1);
		pose.vecPosition[2] = dbgPos(2);
	}

	shmem.SetPose(openVRID, pose);

	// Only after the raw pose is published, so the app's base-station lock never sees the lead.
	if (openVRID < vr::k_unMaxTrackedDeviceCount)
	{
		double leadSeconds = trackerLead[openVRID].load(std::memory_order_relaxed);
		if (leadSeconds > 0)
		{
			lead::PoseState state;
			state.poseTimeOffset = pose.poseTimeOffset;
			for (int i = 0; i < 3; i++)
			{
				state.velocity[i] = pose.vecVelocity[i];
				state.angularVelocity[i] = pose.vecAngularVelocity[i];
			}
			state.poseIsValid = pose.poseIsValid;
			state.deviceIsConnected = pose.deviceIsConnected;
			state.trackingOk = pose.result == vr::TrackingResult_Running_OK;
			pose.poseTimeOffset = lead::ApplyLead(state, leadSeconds);
		}
	}

	auto& tf = transforms[openVRID];

	if (tf.quash) {
		pose.vecPosition[0] = -pose.vecWorldFromDriverTranslation[0];
		pose.vecPosition[1] = -pose.vecWorldFromDriverTranslation[1] + 9001; // put it 9001m above the origin
		pose.vecPosition[2] = -pose.vecWorldFromDriverTranslation[2];
	} else if (tf.enabled)
	{
		pose.vecPosition[0] *= tf.scale;
		pose.vecPosition[1] *= tf.scale;
		pose.vecPosition[2] *= tf.scale;

		auto deviceWorldPose = toIsoPose(pose);
		tf.currentRate = GetTransformDeltaSize(tf.currentRate, deviceWorldPose, tf.transform, tf.targetTransform);
		double lerp = GetTransformRate(tf.currentRate);

		BlendTransform(tf, deviceWorldPose);
		ApplyTransform(tf, pose);
	}

	return true;
}

void ServerTrackedDeviceProvider::HandleApplyRandomOffset() {
	std::random_device gen;
	std::uniform_real_distribution<double> d(-1, 1);
	auto init = Eigen::Vector3d(d(gen), d(gen), d(gen));
	auto posOffset = init * 0.25f;

	debugTransform = posOffset;
	debugRotation = Eigen::Quaterniond::Identity();

	std::ostringstream oss;
	oss << "Applied random offset: " << posOffset << " from init " << init << std::endl;
	LOG("%s", oss.str().c_str());
}