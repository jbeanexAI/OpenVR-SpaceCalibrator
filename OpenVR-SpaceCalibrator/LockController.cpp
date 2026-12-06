#include "stdafx.h"
#include "LockController.h"
#include "Configuration.h"
#include "DriftCorrection.h"
#include "../Version.h"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <mswsock.h>
#include <shlobj.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <fstream>

#pragma comment(lib, "ws2_32.lib")

namespace
{
	lock::BaseStationLock baseLock;
	double qpcFrequency = 0;
	double latestSampleTime = 0;
	double lastDeviceRefresh = -10;
	double appStartUnix = 0;

	bool startupChecked = false;
	double startupWaitBegan = -1;
	bool startupWaitLogged = false;

	int lockCorrections = 0;
	bool basesDirty = false;
	double lastBaseSave = 0;

	struct Blend
	{
		bool active = false;
		lock::Pose base = lock::Pose::Identity();
		lock::Pose delta = lock::Pose::Identity();
		double start = 0, duration = 0;
	} blend;

	drift::LastCorrection lastCorrection;
	bool hasLastCorrection = false;
	double lastAcceptedAt = 0;

	SOCKET sock = INVALID_SOCKET;
	std::string socketError = "not started";

	std::deque<std::string> logLines;
	std::ofstream logFile;
	bool logFileTried = false;

	double UnixNow()
	{
		using namespace std::chrono;
		return duration_cast<duration<double>>(system_clock::now().time_since_epoch()).count();
	}

	void OpenLogFile()
	{
		if (logFileTried)
			return;
		logFileTried = true;

		PWSTR root = NULL;
		if (S_OK != SHGetKnownFolderPath(FOLDERID_LocalAppDataLow, 0, NULL, &root))
		{
			CoTaskMemFree(root);
			return;
		}
		std::wstring path(root);
		CoTaskMemFree(root);

		path += LR"(\OpenVR-SpaceCalibrator)";
		CreateDirectoryW(path.c_str(), 0);
		path += LR"(\Logs)";
		CreateDirectoryW(path.c_str(), 0);
		path += LR"(\jb-lock-events.txt)";

		WIN32_FILE_ATTRIBUTE_DATA info;
		if (GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &info) && (info.nFileSizeHigh > 0 || info.nFileSizeLow > 4 * 1024 * 1024))
			MoveFileExW(path.c_str(), (path + L".old").c_str(), MOVEFILE_REPLACE_EXISTING);

		logFile.open(path, std::ios::app);
	}

	void Log(const std::string &message)
	{
		SYSTEMTIME now;
		GetLocalTime(&now);
		char stamp[40];
		snprintf(stamp, sizeof stamp, "%04d-%02d-%02d %02d:%02d:%02d", now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond);

		logLines.push_back(std::string(stamp + 11) + "  " + message);
		while (logLines.size() > 200)
			logLines.pop_front();

		OpenLogFile();
		if (logFile.is_open())
		{
			logFile << stamp << "  " << message << "\n";
			logFile.flush();
		}
		OutputDebugStringA(("jb-lock: " + message + "\n").c_str());
	}

	std::string Format(const char *fmt, ...)
	{
		char buf[1024];
		va_list args;
		va_start(args, fmt);
		vsnprintf(buf, sizeof buf, fmt, args);
		va_end(args);
		return buf;
	}

	lock::Pose CalibrationPose(const CalibrationContext &ctx)
	{
		Eigen::Vector3d euler = ctx.calibratedRotation * EIGEN_PI / 180.0;
		lock::Pose pose = lock::Pose::Identity();
		pose.linear() = (Eigen::AngleAxisd(euler(0), Eigen::Vector3d::UnitZ()) *
			Eigen::AngleAxisd(euler(1), Eigen::Vector3d::UnitY()) *
			Eigen::AngleAxisd(euler(2), Eigen::Vector3d::UnitX())).toRotationMatrix();
		pose.translation() = ctx.calibratedTranslation * 0.01;
		return pose;
	}

	void SetCalibrationPose(CalibrationContext &ctx, const lock::Pose &pose)
	{
		Eigen::Matrix3d rotation = Eigen::Quaterniond(Eigen::Matrix3d(pose.linear())).normalized().toRotationMatrix();
		ctx.calibratedRotation = rotation.eulerAngles(2, 1, 0) * 180.0 / EIGEN_PI;
		ctx.calibratedTranslation = pose.translation() * 100.0;
	}

	bool Active(const CalibrationContext &ctx)
	{
		return ctx.state == CalibrationState::None && ctx.validProfile && ctx.enabled;
	}

	void RefreshDevices(const CalibrationContext &ctx)
	{
		char buffer[vr::k_unMaxPropertyStringSize];
		for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
		{
			auto deviceClass = vr::VRSystem()->GetTrackedDeviceClass(id);
			lock::DeviceKind kind = lock::DeviceKind::Ignored;
			std::string serial;
			if (deviceClass != vr::TrackedDeviceClass_Invalid)
			{
				vr::ETrackedPropertyError err = vr::TrackedProp_Success;
				vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_TrackingSystemName_String, buffer, sizeof buffer, &err);
				std::string system = err == vr::TrackedProp_Success ? buffer : "";
				vr::VRSystem()->GetStringTrackedDeviceProperty(id, vr::Prop_SerialNumber_String, buffer, sizeof buffer, &err);
				serial = err == vr::TrackedProp_Success ? buffer : "";

				if (!serial.empty() && system == ctx.targetTrackingSystem)
				{
					if (deviceClass == vr::TrackedDeviceClass_TrackingReference)
						kind = lock::DeviceKind::BaseStation;
					else if (deviceClass == vr::TrackedDeviceClass_Controller || deviceClass == vr::TrackedDeviceClass_GenericTracker)
						kind = lock::DeviceKind::Tracked;
				}
			}
			baseLock.SetDevice((int)id, kind, serial);
		}
	}

	// Keeps the saved base station poses consistent with the calibration after the universe moved by `universeDelta`.
	void SnapshotBases(CalibrationContext &ctx, const lock::Pose &universeDelta)
	{
		for (auto &kv : ctx.savedBaseStations)
			kv.second = universeDelta * kv.second;
		for (const auto &kv : baseLock.BasePoses())
			ctx.savedBaseStations[kv.first] = kv.second;
		basesDirty = false;
	}

	lock::Pose BlendPose(double time)
	{
		double fraction = blend.duration > 0 ? (time - blend.start) / blend.duration : 1.0;
		return drift::Blend(blend.delta, fraction) * blend.base;
	}

	void ApplyUniverseChange(CalibrationContext &ctx, const lock::Pose &universeDelta, double time)
	{
		if (blend.active)
		{
			blend.base = blend.base * universeDelta.inverse();
			SetCalibrationPose(ctx, BlendPose(time));
		}
		else
		{
			SetCalibrationPose(ctx, CalibrationPose(ctx) * universeDelta.inverse());
		}
		ScanAndApplyProfile(ctx);
		ctx.calibrationChangedAt = UnixNow();
		SnapshotBases(ctx, universeDelta);
		SaveProfile(ctx);
	}

	void HandleEvent(CalibrationContext &ctx, const lock::Event &event, double time)
	{
		std::string text = std::string("Lighthouse change ") + lock::DecisionName(event.decision) + " (" + event.source + "): " + event.detail;

		if (event.decision == lock::Decision::Unchanged)
		{
			basesDirty = true;
			Log(text);
			return;
		}
		if (event.decision != lock::Decision::Corrected)
		{
			Log(text);
			return;
		}
		if (!Active(ctx))
		{
			Log(text + "; not applied, no active calibration");
			return;
		}
		if (!ctx.baseStationLock)
		{
			Log(text + "; not applied, base-station lock is off");
			return;
		}
		if (std::abs(ctx.calibratedScale - 1.0) > 1e-9)
		{
			Log(text + "; not applied, the profile's scale isn't 1");
			return;
		}

		ApplyUniverseChange(ctx, event.universeDelta, time);
		lockCorrections++;
		Log(text + "; calibration corrected and saved");
	}

	void StartupCheck(CalibrationContext &ctx, double time)
	{
		if (startupChecked)
			return;
		if (startupWaitBegan < 0)
			startupWaitBegan = time;

		auto current = baseLock.BasePoses();
		if (ctx.savedBaseStations.empty())
		{
			if (current.size() >= 2 && time - startupWaitBegan >= 5.0)
			{
				SnapshotBases(ctx, lock::Pose::Identity());
				SaveProfile(ctx);
				Log(Format("Saved %d base station poses with the profile; later sessions are checked against them", (int)current.size()));
				startupChecked = true;
			}
			return;
		}

		int matched = 0;
		for (const auto &kv : ctx.savedBaseStations)
			matched += current.count(kv.first) ? 1 : 0;
		bool waitForAll = matched < (int)ctx.savedBaseStations.size() && time - startupWaitBegan < 15.0;
		if (matched < 2 || waitForAll || time - startupWaitBegan < 3.0)
		{
			if (!startupWaitLogged && time - startupWaitBegan >= 60.0)
			{
				Log(Format("Startup check waiting: %d of %d saved base stations have reported a pose", matched, (int)ctx.savedBaseStations.size()));
				startupWaitLogged = true;
			}
			return;
		}

		startupChecked = true;
		auto check = lock::CompareBaseSets(ctx.savedBaseStations, current);
		std::string text = std::string("Startup check ") + lock::DecisionName(check.decision) + ": " + check.detail;
		if (check.decision == lock::Decision::Corrected)
		{
			if (!ctx.baseStationLock)
			{
				Log(text + "; not applied, base-station lock is off");
				return;
			}
			ApplyUniverseChange(ctx, check.universeDelta, time);
			lockCorrections++;
			Log(text + "; calibration corrected and saved");
			return;
		}
		if (check.decision == lock::Decision::Unchanged)
			basesDirty = true;
		Log(text);
	}

	void StepBlend(CalibrationContext &ctx, double time)
	{
		if (!blend.active)
			return;
		if (!Active(ctx))
		{
			blend.active = false;
			lastCorrection.state = "cancelled";
			Log(Format("Drift correction #%lld cancelled: the calibration is no longer active", lastCorrection.id));
			return;
		}

		SetCalibrationPose(ctx, BlendPose(time));
		ScanAndApplyProfile(ctx);
		if (blend.duration > 0 && time - blend.start < blend.duration)
			return;

		blend.active = false;
		ctx.calibrationChangedAt = UnixNow();
		lastCorrection.appliedAt = ctx.calibrationChangedAt;
		lastCorrection.state = "applied";
		SaveProfile(ctx);
		Log(Format("Drift correction #%lld applied and saved", lastCorrection.id));
	}

	drift::Status CurrentStatus(const CalibrationContext &ctx)
	{
		drift::Status status;
		status.calibrated = Active(ctx);
		status.calibrationChangedAt = ctx.calibrationChangedAt > 0 ? ctx.calibrationChangedAt : appStartUnix;
		status.autoCorrect = ctx.acceptDriftCorrections;
		status.lockEnabled = ctx.baseStationLock;
		status.lockEvents = lockCorrections;
		status.hasLastCorrection = hasLastCorrection;
		status.last = lastCorrection;
		return status;
	}

	void AcceptCorrection(CalibrationContext &ctx, const drift::Request &request, double now, double time)
	{
		// The delta is in the standing universe; the calibration lives in raw tracking space.
		vr::HmdMatrix34_t m = vr::VRSystem()->GetRawZeroPoseToStandingAbsoluteTrackingPose();
		Eigen::Matrix3d rotation;
		for (int i = 0; i < 3; i++)
			for (int j = 0; j < 3; j++)
				rotation(i, j) = m.m[i][j];
		lock::Pose standingFromRaw = lock::Pose::Identity();
		standingFromRaw.linear() = Eigen::Quaterniond(rotation).normalized().toRotationMatrix();
		standingFromRaw.translation() = Eigen::Vector3d(m.m[0][3], m.m[1][3], m.m[2][3]);

		lock::Pose delta = drift::ToPose(request.rotation, request.translation);
		blend.base = blend.active ? blend.delta * blend.base : CalibrationPose(ctx);
		blend.active = true;
		blend.delta = standingFromRaw.inverse() * delta * standingFromRaw;
		blend.start = time;
		blend.duration = request.blendSeconds;

		lastAcceptedAt = now;
		hasLastCorrection = true;
		lastCorrection = drift::LastCorrection();
		lastCorrection.id = request.id;
		lastCorrection.acceptedAt = now;
		lastCorrection.rotation = request.rotation;
		lastCorrection.translation = request.translation;
		lastCorrection.blendSeconds = request.blendSeconds;
		lastCorrection.reason = request.reason;
		lastCorrection.state = "blending";

		StepBlend(ctx, time);
	}

	void ServeRequests(CalibrationContext &ctx, double time)
	{
		if (sock == INVALID_SOCKET)
			return;

		for (int i = 0; i < 16; i++)
		{
			char buf[4096];
			sockaddr_in from;
			int fromLen = sizeof from;
			int n = recvfrom(sock, buf, sizeof buf, 0, (sockaddr *)&from, &fromLen);
			if (n == SOCKET_ERROR)
			{
				if (WSAGetLastError() == WSAECONNRESET)
					continue;
				break;
			}

			drift::Request request = drift::ParseRequest(std::string(buf, n));
			drift::Status status = CurrentStatus(ctx);
			double now = UnixNow();
			bool accepted = false;
			std::string reply = drift::Handle(request, status, now, lastAcceptedAt, accepted);

			if (request.type == "correct")
			{
				std::string id = request.hasId ? std::to_string(request.id) : "?";
				std::string summary = Format("%.1f mm / %.2f deg over %.1f s, reason \"%s\"", request.translation.norm() * 1000.0,
					(double)(drift::RotationAngle(request.rotation) * 180.0 / EIGEN_PI), request.blendSeconds, request.reason.c_str());
				if (accepted)
				{
					AcceptCorrection(ctx, request, now, time);
					Log("Drift correction #" + id + " accepted: " + summary);
				}
				else
				{
					std::string error = request.error.empty() ? drift::Check(request, status, now, lastAcceptedAt) : request.error;
					Log("Drift correction #" + id + " rejected (" + error + "): " + summary);
				}
			}

			sendto(sock, reply.data(), (int)reply.size(), 0, (sockaddr *)&from, fromLen);
		}
	}
}

void LockInit()
{
	appStartUnix = UnixNow();
	LARGE_INTEGER frequency;
	QueryPerformanceFrequency(&frequency);
	qpcFrequency = (double)frequency.QuadPart;

	WSADATA wsa;
	if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
	{
		socketError = "Winsock unavailable";
		Log("Drift-monitor interface off: " + socketError);
		return;
	}

	sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (sock == INVALID_SOCKET)
	{
		socketError = Format("socket error %d", WSAGetLastError());
		Log("Drift-monitor interface off: " + socketError);
		return;
	}

	BOOL exclusive = TRUE;
	setsockopt(sock, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&exclusive, sizeof exclusive);
	u_long nonBlocking = 1;
	ioctlsocket(sock, FIONBIO, &nonBlocking);
	BOOL reportReset = FALSE;
	DWORD returned = 0;
	WSAIoctl(sock, SIO_UDP_CONNRESET, &reportReset, sizeof reportReset, NULL, 0, &returned, NULL, NULL);

	sockaddr_in addr = {};
	addr.sin_family = AF_INET;
	addr.sin_port = htons((u_short)drift::Port);
	inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
	if (bind(sock, (sockaddr *)&addr, sizeof addr) == SOCKET_ERROR)
	{
		socketError = Format("can't listen on 127.0.0.1:%d (error %d, is another copy running?)", drift::Port, WSAGetLastError());
		closesocket(sock);
		sock = INVALID_SOCKET;
		Log("Drift-monitor interface off: " + socketError);
		return;
	}

	socketError.clear();
	Log(Format("Started (build %s). Listening for drift-monitor requests on 127.0.0.1:%d", SPACECAL_BUILD_ID, drift::Port));
}

void LockShutdown(CalibrationContext &ctx)
{
	if (basesDirty && Active(ctx))
	{
		SnapshotBases(ctx, lock::Pose::Identity());
		SaveProfile(ctx);
	}
	if (sock != INVALID_SOCKET)
	{
		closesocket(sock);
		sock = INVALID_SOCKET;
		WSACleanup();
	}
}

void LockPushPose(const protocol::DriverPoseShmem::AugmentedPose &augmented)
{
	if (qpcFrequency <= 0)
		return;

	const auto &p = augmented.pose;
	Eigen::Quaterniond worldFromDriver(p.qWorldFromDriverRotation.w, p.qWorldFromDriverRotation.x, p.qWorldFromDriverRotation.y, p.qWorldFromDriverRotation.z);
	Eigen::Vector3d worldFromDriverT(p.vecWorldFromDriverTranslation[0], p.vecWorldFromDriverTranslation[1], p.vecWorldFromDriverTranslation[2]);
	Eigen::Quaterniond rotation = worldFromDriver * Eigen::Quaterniond(p.qRotation.w, p.qRotation.x, p.qRotation.y, p.qRotation.z);

	lock::PoseSample sample;
	sample.device = augmented.deviceId;
	sample.time = augmented.sample_time.QuadPart / qpcFrequency;
	sample.pose.linear() = rotation.normalized().toRotationMatrix();
	sample.pose.translation() = worldFromDriverT + worldFromDriver * Eigen::Vector3d(p.vecPosition[0], p.vecPosition[1], p.vecPosition[2]);
	sample.valid = p.poseIsValid;

	if (sample.time > latestSampleTime)
		latestSampleTime = sample.time;
	baseLock.Push(sample);
}

void LockTick(CalibrationContext &ctx, double time)
{
	if (time - lastDeviceRefresh >= 1.0)
	{
		RefreshDevices(ctx);
		lastDeviceRefresh = time;
	}

	ServeRequests(ctx, time);

	for (const auto &event : baseLock.Poll(latestSampleTime))
		HandleEvent(ctx, event, time);

	if (Active(ctx))
		StartupCheck(ctx, time);

	StepBlend(ctx, time);

	if (basesDirty && Active(ctx) && time - lastBaseSave >= 600.0)
	{
		SnapshotBases(ctx, lock::Pose::Identity());
		SaveProfile(ctx);
		lastBaseSave = time;
	}
}

void LockCalibrationChanged(CalibrationContext &ctx)
{
	if (blend.active)
	{
		blend.active = false;
		lastCorrection.state = "cancelled";
		Log(Format("Drift correction #%lld cancelled: the calibration was replaced", lastCorrection.id));
	}

	ctx.calibrationChangedAt = UnixNow();
	ctx.savedBaseStations.clear();
	if (ctx.validProfile)
	{
		SnapshotBases(ctx, lock::Pose::Identity());
		Log(Format("Calibration replaced; saved %d base station poses with it", (int)ctx.savedBaseStations.size()));
	}
	else
	{
		Log("Calibration cleared");
	}
	startupChecked = true;
}

bool LockBlending()
{
	return blend.active;
}

const std::deque<std::string> &LockLogLines()
{
	return logLines;
}

const std::vector<std::string> &LockInconsistentBases()
{
	return baseLock.InconsistentBases();
}

std::string LockStatusText(const CalibrationContext &ctx)
{
	int bases = (int)baseLock.BasePoses().size();
	std::string text = Format("%d base station(s) reporting, %d lock correction(s) this session", bases, lockCorrections);
	if (!ctx.baseStationLock)
		text += ", lock off";
	else if (!Active(ctx))
		text += ", waiting for an active calibration";
	return text;
}

std::string DriftStatusText(const CalibrationContext &ctx)
{
	if (sock == INVALID_SOCKET)
		return "Drift monitor: unavailable (" + socketError + ")";
	std::string text = Format("Drift monitor: listening on 127.0.0.1:%d", drift::Port);
	if (hasLastCorrection)
		text += Format(", last correction #%lld %s", lastCorrection.id, lastCorrection.state.c_str());
	return text;
}
