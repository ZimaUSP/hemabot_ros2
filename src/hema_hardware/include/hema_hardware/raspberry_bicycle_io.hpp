// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#ifndef HEMA_HARDWARE__RASPBERRY_BICYCLE_IO_HPP_
#define HEMA_HARDWARE__RASPBERRY_BICYCLE_IO_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hema_bicycle_backend/bicycle_backend.hpp"

namespace hema_hardware
{

struct RaspberryBicycleIoConfig
{
  std::string gpio_chip = "/dev/gpiochip0";
  std::string pwm_chip = "/sys/class/pwm/pwmchip0";
  int left_pwm_channel = 0;
  int right_pwm_channel = 1;
  int left_reverse_gpio = -1;
  int right_reverse_gpio = -1;
  int left_brake_gpio = -1;
  int right_brake_gpio = -1;
  int left_hall_gpio = -1;
  int right_hall_gpio = -1;
  int pwm_frequency_hz = 0;
  int pulses_per_revolution = 0;
  double velocity_zero_timeout_s = 0.3;
  bool brake_available = false;
  bool brake_active_low = true;
  bool left_reverse_high_for_negative = false;
  bool right_reverse_high_for_negative = false;
};

struct HallEvents
{
  std::vector<std::uint64_t> left_rising_ns;
  std::vector<std::uint64_t> right_rising_ns;
};

class RaspberryPlatform
{
public:
  virtual ~RaspberryPlatform() = default;
  virtual bool configure(const RaspberryBicycleIoConfig & config) = 0;
  virtual bool write_outputs(
    double left_duty, double right_duty,
    bool left_reverse_high, bool right_reverse_high,
    bool brake_requested) = 0;
  virtual bool read_hall_events(HallEvents & events) = 0;
  virtual std::uint64_t monotonic_time_ns() const = 0;
  virtual void shutdown() = 0;
};

std::unique_ptr<RaspberryPlatform> make_linux_raspberry_platform();

class RaspberryBicycleIo : public hema_bicycle_backend::BicycleIo
{
public:
  explicit RaspberryBicycleIo(const RaspberryBicycleIoConfig & config);
  RaspberryBicycleIo(
    const RaspberryBicycleIoConfig & config,
    std::unique_ptr<RaspberryPlatform> platform);

  bool configure() override;
  bool read(
    hema_bicycle_backend::BicycleFeedback & feedback, double now_s) override;
  bool apply(const hema_bicycle_backend::BicycleOutput & output) override;
  void shutdown() override;

private:
  struct WheelCounter
  {
    std::uint64_t last_rising_ns = 0;
    std::int64_t ticks = 0;
    double velocity_rad_s = 0.0;
    int direction = 1;
  };

  bool valid_config() const;
  void update_wheel(
    WheelCounter & counter, const std::vector<std::uint64_t> & events,
    hema_drive_core::WheelFeedback & wheel, double & pulse_age_s,
    double now_s, std::uint64_t monotonic_now_ns);

  RaspberryBicycleIoConfig config_;
  std::unique_ptr<RaspberryPlatform> platform_;
  WheelCounter left_;
  WheelCounter right_;
  std::uint64_t configured_ns_ = 0;
  bool configured_ = false;
};

}  // namespace hema_hardware

#endif  // HEMA_HARDWARE__RASPBERRY_BICYCLE_IO_HPP_
