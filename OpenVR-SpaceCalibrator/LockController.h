#pragma once

#include "Calibration.h"

#include <deque>
#include <string>
#include <vector>

// Base-station lock and drift-monitor corrections, layered on top of the one-shot calibration.
void LockInit();
void LockShutdown(CalibrationContext &ctx);
void LockPushPose(const protocol::DriverPoseShmem::AugmentedPose &pose);
void LockTick(CalibrationContext &ctx, double time);

// Call when the calibration is replaced (new calibration, manual edit, cleared).
void LockCalibrationChanged(CalibrationContext &ctx);

bool LockBlending();
const std::deque<std::string> &LockLogLines();
std::string LockStatusText(const CalibrationContext &ctx);
std::string DriftStatusText(const CalibrationContext &ctx);
const std::vector<std::string> &LockInconsistentBases();
