// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include "hema_drive_core/drive_backend.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hema_drive_core
{

bool finite_wheel_speeds(const WheelSpeeds & value)
{
  return std::isfinite(value.left) && std::isfinite(value.right);
}

WheelSpeeds limit_preserving_curvature(
  const WheelSpeeds & command, const WheelSpeeds & maximum)
{
  if (!finite_wheel_speeds(command) || !finite_wheel_speeds(maximum) ||
    maximum.left <= 0.0 || maximum.right <= 0.0)
  {
    throw std::invalid_argument("wheel commands and positive limits must be finite");
  }
  double scale = 1.0;
  if (std::abs(command.left) > maximum.left) {
    scale = std::min(scale, maximum.left / std::abs(command.left));
  }
  if (std::abs(command.right) > maximum.right) {
    scale = std::min(scale, maximum.right / std::abs(command.right));
  }
  return {command.left * scale, command.right * scale};
}

std::string to_string(BackendState state)
{
  switch (state) {
    case BackendState::kUnconfigured: return "unconfigured";
    case BackendState::kInactive: return "inactive";
    case BackendState::kStopped: return "stopped";
    case BackendState::kDriving: return "driving";
    case BackendState::kWaitingForStop: return "waiting_for_stop";
    case BackendState::kDirectionSettling: return "direction_settling";
    case BackendState::kFault: return "fault";
  }
  return "unknown";
}

std::string to_string(FaultCode fault)
{
  switch (fault) {
    case FaultCode::kNone: return "none";
    case FaultCode::kInvalidConfiguration: return "invalid_configuration";
    case FaultCode::kNotCalibrated: return "not_calibrated";
    case FaultCode::kInvalidCommand: return "invalid_command";
    case FaultCode::kFeedbackLost: return "feedback_lost";
    case FaultCode::kReversalTimeout: return "reversal_timeout";
    case FaultCode::kIoFailure: return "io_failure";
  }
  return "unknown";
}

}  // namespace hema_drive_core
