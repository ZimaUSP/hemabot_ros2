// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include "hema_hardware/raspberry_bicycle_io.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace hema_hardware
{

namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

bool valid_gpio(int value)
{
  return value >= 0;
}

bool finite_unit(double value)
{
  return std::isfinite(value) && value >= 0.0 && value <= 1.0;
}

}  // namespace

RaspberryBicycleIo::RaspberryBicycleIo(const RaspberryBicycleIoConfig & config)
: RaspberryBicycleIo(config, make_linux_raspberry_platform())
{
}

RaspberryBicycleIo::RaspberryBicycleIo(
  const RaspberryBicycleIoConfig & config,
  std::unique_ptr<RaspberryPlatform> platform)
: config_(config), platform_(std::move(platform))
{
}

bool RaspberryBicycleIo::configure()
{
  if (configured_ || !platform_ || !valid_config() || !platform_->configure(config_)) {
    return false;
  }
  configured_ns_ = platform_->monotonic_time_ns();
  configured_ = configured_ns_ > 0;
  if (!configured_) {
    platform_->shutdown();
  }
  return configured_;
}

bool RaspberryBicycleIo::read(
  hema_bicycle_backend::BicycleFeedback & feedback, double now_s)
{
  if (!configured_ || !std::isfinite(now_s) || now_s < 0.0) {
    return false;
  }
  HallEvents events;
  if (!platform_->read_hall_events(events)) {
    return false;
  }
  const std::uint64_t monotonic_now_ns = platform_->monotonic_time_ns();
  if (monotonic_now_ns < configured_ns_) {
    return false;
  }
  update_wheel(
    left_, events.left_rising_ns, feedback.wheels.left,
    feedback.left_pulse_age_s, now_s, monotonic_now_ns);
  update_wheel(
    right_, events.right_rising_ns, feedback.wheels.right,
    feedback.right_pulse_age_s, now_s, monotonic_now_ns);
  feedback.left_signal_valid = true;
  feedback.right_signal_valid = true;
  return true;
}

bool RaspberryBicycleIo::apply(const hema_bicycle_backend::BicycleOutput & output)
{
  if (!configured_ || !finite_unit(output.left_throttle_duty) ||
    !finite_unit(output.right_throttle_duty))
  {
    return false;
  }
  const double left_duty = output.throttle_enabled ? output.left_throttle_duty : 0.0;
  const double right_duty = output.throttle_enabled ? output.right_throttle_duty : 0.0;
  if (!platform_->write_outputs(
      left_duty, right_duty,
      output.left_reverse_high, output.right_reverse_high,
      output.brake_requested))
  {
    return false;
  }
  left_.direction =
    output.left_reverse_high == config_.left_reverse_high_for_negative ? -1 : 1;
  right_.direction =
    output.right_reverse_high == config_.right_reverse_high_for_negative ? -1 : 1;
  return true;
}

void RaspberryBicycleIo::shutdown()
{
  if (platform_) {
    platform_->shutdown();
  }
  configured_ = false;
}

bool RaspberryBicycleIo::valid_config() const
{
  const std::array<int, 6> gpios = {
    config_.left_reverse_gpio, config_.right_reverse_gpio,
    config_.left_brake_gpio, config_.right_brake_gpio,
    config_.left_hall_gpio, config_.right_hall_gpio,
  };
  if (config_.gpio_chip.empty() || config_.pwm_chip.empty() ||
    config_.left_pwm_channel < 0 || config_.right_pwm_channel < 0 ||
    config_.left_pwm_channel == config_.right_pwm_channel ||
    config_.pwm_frequency_hz <= 0 || config_.pulses_per_revolution <= 0 ||
    !std::isfinite(config_.velocity_zero_timeout_s) ||
    config_.velocity_zero_timeout_s <= 0.0)
  {
    return false;
  }
  for (std::size_t index = 0; index < gpios.size(); ++index) {
    if (!valid_gpio(gpios[index])) {
      return false;
    }
    if (std::find(gpios.begin(), gpios.begin() + index, gpios[index]) !=
      gpios.begin() + index)
    {
      return false;
    }
  }
  return config_.brake_available;
}

void RaspberryBicycleIo::update_wheel(
  WheelCounter & counter, const std::vector<std::uint64_t> & events,
  hema_drive_core::WheelFeedback & wheel, double & pulse_age_s,
  double now_s, std::uint64_t monotonic_now_ns)
{
  const double radians_per_tick = kTwoPi / config_.pulses_per_revolution;
  for (const std::uint64_t timestamp_ns : events) {
    if (timestamp_ns == 0 || timestamp_ns > monotonic_now_ns ||
      (counter.last_rising_ns != 0 && timestamp_ns <= counter.last_rising_ns))
    {
      continue;
    }
    if (counter.last_rising_ns != 0) {
      const double period_s = static_cast<double>(timestamp_ns - counter.last_rising_ns) * 1e-9;
      counter.velocity_rad_s = counter.direction * radians_per_tick / period_s;
    }
    counter.last_rising_ns = timestamp_ns;
    counter.ticks += counter.direction;
  }

  const std::uint64_t reference_ns = counter.last_rising_ns == 0 ?
    configured_ns_ : counter.last_rising_ns;
  pulse_age_s = static_cast<double>(monotonic_now_ns - reference_ns) * 1e-9;
  if (pulse_age_s >= config_.velocity_zero_timeout_s) {
    counter.velocity_rad_s = 0.0;
  }
  wheel.position_rad = counter.ticks * radians_per_tick;
  wheel.velocity_rad_s = counter.velocity_rad_s;
  wheel.sample_time_s = now_s - pulse_age_s;
  wheel.valid = counter.last_rising_ns != 0;
}

}  // namespace hema_hardware
