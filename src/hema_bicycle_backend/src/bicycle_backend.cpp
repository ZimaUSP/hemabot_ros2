// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include "hema_bicycle_backend/bicycle_backend.hpp"

#include <algorithm>
#include <cmath>

namespace hema_bicycle_backend
{

using hema_drive_core::BackendState;
using hema_drive_core::FaultCode;
using hema_drive_core::StopReason;
using hema_drive_core::WheelSpeeds;

namespace
{

bool positive_finite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool non_negative_finite(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool valid_calibration(const WheelCalibration & value)
{
  return non_negative_finite(value.minimum_drive_duty) &&
         non_negative_finite(value.duty_per_rad_s) &&
         positive_finite(value.maximum_duty) && value.maximum_duty <= 1.0 &&
         value.minimum_drive_duty <= value.maximum_duty;
}

}  // namespace

BicycleBackend::BicycleBackend(const BicycleBackendConfig & config, BicycleIo & io)
: config_(config), io_(io)
{
}

bool BicycleBackend::valid_config() const
{
  return positive_finite(config_.command_timeout_s) &&
         positive_finite(config_.startup_feedback_timeout_s) &&
         positive_finite(config_.feedback_timeout_s) &&
         positive_finite(config_.reversal_stop_timeout_s) &&
         non_negative_finite(config_.stopped_confirm_s) &&
         non_negative_finite(config_.reverse_settle_s) &&
         non_negative_finite(config_.stopped_speed_threshold_rad_s) &&
         positive_finite(config_.command_stop_threshold_rad_s) &&
         positive_finite(config_.maximum_speed_rad_s.left) &&
         positive_finite(config_.maximum_speed_rad_s.right) &&
         valid_calibration(config_.left) && valid_calibration(config_.right);
}

bool BicycleBackend::configure()
{
  if (status_.state != BackendState::kUnconfigured) {
    return false;
  }
  if (!valid_config()) {
    set_fault(FaultCode::kInvalidConfiguration, StopReason::kRequested);
    return false;
  }
  if (!config_.calibration_validated) {
    set_fault(FaultCode::kNotCalibrated, StopReason::kRequested);
    return false;
  }
  if (!io_.configure()) {
    set_fault(FaultCode::kIoFailure, StopReason::kRequested);
    return false;
  }
  io_configured_ = true;
  if (!apply(safe_output())) {
    set_fault(FaultCode::kIoFailure, StopReason::kRequested);
    return false;
  }
  status_.state = BackendState::kInactive;
  return true;
}

bool BicycleBackend::activate(double now_s)
{
  if (status_.state != BackendState::kInactive || !valid_time(now_s)) {
    return false;
  }
  command_active_ = false;
  command_ = {};
  status_.state = BackendState::kStopped;
  status_.last_stop = StopReason::kNone;
  if (!apply(safe_output())) {
    set_fault(FaultCode::kIoFailure, StopReason::kRequested);
    return false;
  }
  return true;
}

hema_drive_core::DriveState BicycleBackend::read_state() const
{
  return feedback_.wheels;
}

hema_drive_core::BackendStatus BicycleBackend::write_velocity(
  const WheelSpeeds & command, double now_s)
{
  const bool active = status_.state == BackendState::kStopped ||
    status_.state == BackendState::kDriving ||
    status_.state == BackendState::kWaitingForStop ||
    status_.state == BackendState::kDirectionSettling;
  if (!active || status_.fault != FaultCode::kNone) {
    return status_;
  }
  if (!valid_time(now_s) || !hema_drive_core::finite_wheel_speeds(command)) {
    set_fault(FaultCode::kInvalidCommand, StopReason::kInvalidCommand);
    return status_;
  }
  command_ = hema_drive_core::limit_preserving_curvature(
    command, config_.maximum_speed_rad_s);
  command_time_s_ = now_s;
  command_active_ = true;

  const double threshold = config_.command_stop_threshold_rad_s;
  if (std::abs(command_.left) < threshold && std::abs(command_.right) < threshold) {
    stop(StopReason::kRequested, now_s);
    return status_;
  }
  desired_left_negative_ = std::abs(command_.left) < threshold ?
    left_negative_ : command_.left < 0.0;
  desired_right_negative_ = std::abs(command_.right) < threshold ?
    right_negative_ : command_.right < 0.0;

  if (status_.state == BackendState::kStopped) {
    if (direction_change_requested()) {
      left_negative_ = desired_left_negative_;
      right_negative_ = desired_right_negative_;
      transition_start_s_ = now_s;
      status_.state = BackendState::kDirectionSettling;
      if (!apply(safe_output())) {
        set_fault(FaultCode::kIoFailure, StopReason::kRequested);
      }
    } else {
      start_driving(now_s);
    }
  } else if (status_.state == BackendState::kDriving && direction_change_requested()) {
    transition_start_s_ = now_s;
    status_.state = BackendState::kWaitingForStop;
    if (!apply(safe_output())) {
      set_fault(FaultCode::kIoFailure, StopReason::kRequested);
    }
  } else if (status_.state == BackendState::kWaitingForStop && !direction_change_requested()) {
    start_driving(now_s);
  } else if (status_.state == BackendState::kDriving) {
    if (!apply(drive_output())) {
      set_fault(FaultCode::kIoFailure, StopReason::kRequested);
    }
  }
  return status_;
}

hema_drive_core::BackendStatus BicycleBackend::update(double now_s)
{
  if (!valid_time(now_s) || status_.state == BackendState::kFault) {
    return status_;
  }
  const bool active = status_.state == BackendState::kStopped ||
    status_.state == BackendState::kDriving ||
    status_.state == BackendState::kWaitingForStop ||
    status_.state == BackendState::kDirectionSettling;
  if (!active) {
    return status_;
  }
  if (command_active_ && now_s - command_time_s_ >= config_.command_timeout_s) {
    stop(StopReason::kCommandTimeout, now_s);
    return status_;
  }
  if (!io_.read(feedback_, now_s)) {
    set_fault(FaultCode::kIoFailure, StopReason::kFeedbackLost);
    return status_;
  }

  if (status_.state == BackendState::kDriving &&
    now_s - drive_start_s_ >= config_.startup_feedback_timeout_s)
  {
    if (!feedback_fresh(
        feedback_.wheels.left, feedback_.left_signal_valid, command_.left, now_s) ||
      !feedback_fresh(
        feedback_.wheels.right, feedback_.right_signal_valid, command_.right, now_s))
    {
      set_fault(FaultCode::kFeedbackLost, StopReason::kFeedbackLost);
      return status_;
    }
  }

  const bool direction_settled = status_.state == BackendState::kDirectionSettling &&
    now_s - transition_start_s_ >= config_.reverse_settle_s;
  if (status_.state == BackendState::kWaitingForStop) {
    if (now_s - transition_start_s_ >= config_.reversal_stop_timeout_s) {
      set_fault(FaultCode::kReversalTimeout, StopReason::kReversalTimeout);
    } else if (wheels_stopped()) {
      left_negative_ = desired_left_negative_;
      right_negative_ = desired_right_negative_;
      transition_start_s_ = now_s;
      status_.state = BackendState::kDirectionSettling;
      if (!apply(safe_output())) {
        set_fault(FaultCode::kIoFailure, StopReason::kRequested);
      }
    }
  } else if (direction_settled) {
    start_driving(now_s);
  }
  return status_;
}

void BicycleBackend::stop(StopReason reason, double /*now_s*/)
{
  command_active_ = false;
  command_ = {};
  status_.last_stop = reason;
  if (status_.state != BackendState::kFault && status_.state != BackendState::kUnconfigured) {
    status_.state = BackendState::kStopped;
  }
  if (!apply(safe_output()) && status_.state != BackendState::kFault) {
    set_fault(FaultCode::kIoFailure, reason);
  }
}

void BicycleBackend::deactivate(double now_s)
{
  stop(StopReason::kDeactivated, now_s);
  if (io_configured_) {
    io_.shutdown();
    io_configured_ = false;
  }
  if (status_.state != BackendState::kFault) {
    status_.state = BackendState::kInactive;
  }
}

hema_drive_core::BackendStatus BicycleBackend::status() const
{
  return status_;
}

hema_drive_core::BackendCapabilities BicycleBackend::capabilities() const
{
  return {config_.brake_available, false, false};
}

bool BicycleBackend::valid_time(double now_s) const
{
  return std::isfinite(now_s) && now_s >= 0.0;
}

bool BicycleBackend::direction_change_requested() const
{
  return desired_left_negative_ != left_negative_ ||
         desired_right_negative_ != right_negative_;
}

bool BicycleBackend::feedback_fresh(
  const hema_drive_core::WheelFeedback & wheel, bool signal_valid,
  double command, double now_s) const
{
  if (std::abs(command) < config_.command_stop_threshold_rad_s) {
    return true;
  }
  return signal_valid && wheel.valid && std::isfinite(wheel.sample_time_s) &&
         wheel.sample_time_s <= now_s &&
         now_s - wheel.sample_time_s <= config_.feedback_timeout_s;
}

bool BicycleBackend::wheels_stopped() const
{
  const auto stopped = [this](
    const hema_drive_core::WheelFeedback & wheel, double pulse_age, bool signal_valid)
    {
      return signal_valid && non_negative_finite(pulse_age) &&
             pulse_age >= config_.stopped_confirm_s &&
             (!wheel.valid ||
             std::abs(wheel.velocity_rad_s) <= config_.stopped_speed_threshold_rad_s);
    };
  return stopped(
    feedback_.wheels.left, feedback_.left_pulse_age_s, feedback_.left_signal_valid) &&
         stopped(
    feedback_.wheels.right, feedback_.right_pulse_age_s, feedback_.right_signal_valid);
}

double BicycleBackend::throttle_for(
  double speed, const WheelCalibration & calibration) const
{
  if (std::abs(speed) < config_.command_stop_threshold_rad_s) {
    return 0.0;
  }
  return std::clamp(
    std::max(
      calibration.minimum_drive_duty,
      calibration.duty_per_rad_s * std::abs(speed)),
    0.0, calibration.maximum_duty);
}

BicycleOutput BicycleBackend::safe_output() const
{
  BicycleOutput output;
  output.left_reverse_high = left_negative_ ?
    config_.left.reverse_high_for_negative : !config_.left.reverse_high_for_negative;
  output.right_reverse_high = right_negative_ ?
    config_.right.reverse_high_for_negative : !config_.right.reverse_high_for_negative;
  output.brake_requested = config_.brake_available;
  return output;
}

BicycleOutput BicycleBackend::drive_output() const
{
  auto output = safe_output();
  output.throttle_enabled = true;
  output.brake_requested = false;
  output.left_throttle_duty = throttle_for(command_.left, config_.left);
  output.right_throttle_duty = throttle_for(command_.right, config_.right);
  return output;
}

bool BicycleBackend::apply(const BicycleOutput & output)
{
  return io_configured_ && io_.apply(output);
}

void BicycleBackend::start_driving(double now_s)
{
  drive_start_s_ = now_s;
  status_.state = BackendState::kDriving;
  if (!apply(drive_output())) {
    set_fault(FaultCode::kIoFailure, StopReason::kRequested);
  }
}

void BicycleBackend::set_fault(FaultCode fault, StopReason reason)
{
  command_active_ = false;
  command_ = {};
  status_.state = BackendState::kFault;
  status_.fault = fault;
  status_.last_stop = reason;
  if (io_configured_) {
    io_.apply(safe_output());
  }
}

}  // namespace hema_bicycle_backend
