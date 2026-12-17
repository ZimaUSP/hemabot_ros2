// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include "hema_hardware/fake_bicycle_io.hpp"

#include <algorithm>
#include <cmath>

namespace hema_hardware
{

FakeBicycleIo::FakeBicycleIo(double maximum_acceleration_rad_s2)
: maximum_acceleration_rad_s2_(maximum_acceleration_rad_s2)
{
}

bool FakeBicycleIo::configure()
{
  configured_ = std::isfinite(maximum_acceleration_rad_s2_) &&
    maximum_acceleration_rad_s2_ > 0.0;
  feedback_.left_signal_valid = configured_;
  feedback_.right_signal_valid = configured_;
  return configured_;
}

bool FakeBicycleIo::read(
  hema_bicycle_backend::BicycleFeedback & feedback, double /*now_s*/)
{
  if (!configured_) {
    return false;
  }
  feedback = feedback_;
  return true;
}

bool FakeBicycleIo::apply(const hema_bicycle_backend::BicycleOutput & output)
{
  if (!configured_) {
    return false;
  }
  throttle_enabled_ = output.throttle_enabled;
  target_ = throttle_enabled_ ? requested_ : hema_drive_core::WheelSpeeds{};
  return true;
}

void FakeBicycleIo::shutdown()
{
  throttle_enabled_ = false;
  target_ = {};
  configured_ = false;
}

void FakeBicycleIo::set_requested_command(const hema_drive_core::WheelSpeeds & command)
{
  requested_ = command;
  if (throttle_enabled_) {
    target_ = requested_;
  }
}

void FakeBicycleIo::advance(double now_s, double period_s)
{
  if (!configured_ || !std::isfinite(now_s) || !std::isfinite(period_s) || period_s < 0.0) {
    return;
  }
  const double maximum_step = maximum_acceleration_rad_s2_ * period_s;
  auto & left = feedback_.wheels.left;
  auto & right = feedback_.wheels.right;
  left.velocity_rad_s = approach(left.velocity_rad_s, target_.left, maximum_step);
  right.velocity_rad_s = approach(right.velocity_rad_s, target_.right, maximum_step);
  left.position_rad += left.velocity_rad_s * period_s;
  right.position_rad += right.velocity_rad_s * period_s;
  left.sample_time_s = now_s;
  right.sample_time_s = now_s;
  left.valid = true;
  right.valid = true;

  const auto pulse_age = [period_s](double velocity, double previous) {
      return std::abs(velocity) > 1e-3 ? 0.0 : previous + period_s;
    };
  feedback_.left_pulse_age_s = pulse_age(
    left.velocity_rad_s, feedback_.left_pulse_age_s);
  feedback_.right_pulse_age_s = pulse_age(
    right.velocity_rad_s, feedback_.right_pulse_age_s);
}

double FakeBicycleIo::approach(double value, double target, double maximum_step)
{
  return value + std::clamp(target - value, -maximum_step, maximum_step);
}

}  // namespace hema_hardware
