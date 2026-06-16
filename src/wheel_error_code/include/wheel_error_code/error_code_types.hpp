/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 */

// This file is auto-generated. Do not edit manually.

#pragma once

namespace wheel_error_code
{

enum class SystemErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 10001,
  kUnknownError = 11000,
};

enum class BridgeErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 20001,
  kUnknownError = 21000,
};

enum class MotionErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 30001,
  kUnknownError = 31000,
};

enum class ChassisCtrlErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 40001,
  kUnknownError = 41000,
};

enum class TeleopXrErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 50001,
  kUnknownError = 51000,
};

enum class NavigationErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 60001,
  kMissingTf = 60002,
  kLocalizationTimeout = 60003,
  kObstacleSensorTimeout = 60004,
  kLifecycleManagerUnavailable = 60005,
  kLifecycleManagerInactive = 60006,
  kStartupTimeout = 60007,
  kMaxRestartReached = 60008,
  kPlannerServerInactive = 60101,
  kControllerServerInactive = 60102,
  kBtNavigatorInactive = 60103,
  kSmootherServerInactive = 60104,
  kBehaviorServerInactive = 60105,
  kWaypointFollowerInactive = 60106,
  kVelocitySmootherInactive = 60107,
  kUnknownError = 61000,
};

enum class SlamErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 70001,
  kMappingStartupFailed = 70002,
  kLocalizationStartupFailed = 70003,
  kLocalizationStateFailed = 70004,
  kMapLoadFailed = 70005,
  kUnknownError = 71000,
};

enum class ArmDriverErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 100001,
  kUnknownError = 101000,
};

enum class DriverErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatErrorServo = 110001,
  kHeartbeatErrorEffector = 110002,
  kHeartbeatErrorImu = 110003,
  kHeartbeatErrorMcu = 110004,
  kHeadRotateServoOfflineError = 110010,
  kHeadPitchServoOfflineError = 110011,
  kWaistPitchServoOfflineError = 110012,
  kWaistLiftServoOfflineError = 110013,
  kHeadRotateServoEnabledError = 110020,
  kHeadRotateServoDisabledError = 110021,
  kHeadPitchServoEnabledError = 110022,
  kHeadPitchServoDisabledError = 110023,
  kWaistPitchServoEnabledError = 110024,
  kWaistPitchServoDisabledError = 110025,
  kWaistLiftServoEnabledError = 110026,
  kWaistLiftServoDisabledError = 110027,
  kLeftEffectorOffline = 110030,
  kRightEffectorOffline = 110031,
  kLeftEffectorFault = 110032,
  kRightEffectorFault = 110033,
  kImuOffline = 110040,
  kMcuOffline = 110050,
  kWaistPitchServoFault = 110060,
  kWaistLiftServoFault = 110070,
  kHeadRotateServoFault = 110080,
  kHeadPitchServoFault = 110090,
  kHeadPitchServoInitFailed = 110100,
  kHeadRotateServoInitFailed = 110200,
  kWaistPitchServoInitFailed = 110300,
  kWaistLiftServoInitFailed = 110400,
};

enum class UserDefinedErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 990001,
  kUserDefinedError1 = 990002,
  kUserDefinedError2 = 990003,
  kUserDefinedError3 = 990004,
  kUserDefinedError4 = 990005,
  kUserDefinedError5 = 990006,
  kUnknownError = 991000,
};

}  // namespace wheel_error_code
