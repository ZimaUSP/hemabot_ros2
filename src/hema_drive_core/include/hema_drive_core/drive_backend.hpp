// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#ifndef HEMA_DRIVE_CORE__DRIVE_BACKEND_HPP_
#define HEMA_DRIVE_CORE__DRIVE_BACKEND_HPP_

#include <string>

namespace hema_drive_core
{

struct WheelSpeeds
{
  double left = 0.0;
  double right = 0.0;
};

struct WheelFeedback
{
  double position_rad = 0.0;
  double velocity_rad_s = 0.0;
  double sample_time_s = 0.0;
  bool valid = false;
};

struct DriveState
{
  WheelFeedback left;
  WheelFeedback right;
};

enum class BackendState
{
  kUnconfigured,
  kInactive,
  kStopped,
  kDriving,
  kWaitingForStop,
  kDirectionSettling,
  kFault,
};

enum class FaultCode
{
  kNone,
  kInvalidConfiguration,
  kNotCalibrated,
  kInvalidCommand,
  kFeedbackLost,
  kReversalTimeout,
  kIoFailure,
};

enum class StopReason
{
  kNone,
  kRequested,
  kCommandTimeout,
  kInvalidCommand,
  kFeedbackLost,
  kReversalTimeout,
  kDeactivated,
};

struct BackendStatus
{
  BackendState state = BackendState::kUnconfigured;
  FaultCode fault = FaultCode::kNone;
  StopReason last_stop = StopReason::kNone;
};

struct BackendCapabilities
{
  bool brake_available = false;
  bool direction_measured = false;
  bool wheel_current_available = false;
};

class DriveBackend
{
public:
  virtual ~DriveBackend() = default;

  virtual bool configure() = 0;
  virtual bool activate(double now_s) = 0;
  virtual DriveState read_state() const = 0;
  virtual BackendStatus write_velocity(const WheelSpeeds & command, double now_s) = 0;
  virtual BackendStatus update(double now_s) = 0;
  virtual void stop(StopReason reason, double now_s) = 0;
  virtual void deactivate(double now_s) = 0;
  virtual BackendStatus status() const = 0;
  virtual BackendCapabilities capabilities() const = 0;
};

bool finite_wheel_speeds(const WheelSpeeds & value);

WheelSpeeds limit_preserving_curvature(
  const WheelSpeeds & command, const WheelSpeeds & maximum);

std::string to_string(BackendState state);
std::string to_string(FaultCode fault);

}  // namespace hema_drive_core

#endif  // HEMA_DRIVE_CORE__DRIVE_BACKEND_HPP_
