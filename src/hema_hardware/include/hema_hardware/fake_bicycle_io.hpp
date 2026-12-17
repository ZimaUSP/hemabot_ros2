// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#ifndef HEMA_HARDWARE__FAKE_BICYCLE_IO_HPP_
#define HEMA_HARDWARE__FAKE_BICYCLE_IO_HPP_

#include "hema_bicycle_backend/bicycle_backend.hpp"

namespace hema_hardware
{

class FakeBicycleIo : public hema_bicycle_backend::BicycleIo
{
public:
  explicit FakeBicycleIo(double maximum_acceleration_rad_s2);

  bool configure() override;
  bool read(
    hema_bicycle_backend::BicycleFeedback & feedback, double now_s) override;
  bool apply(const hema_bicycle_backend::BicycleOutput & output) override;
  void shutdown() override;

  void set_requested_command(const hema_drive_core::WheelSpeeds & command);
  void advance(double now_s, double period_s);

private:
  static double approach(double value, double target, double maximum_step);

  double maximum_acceleration_rad_s2_;
  bool configured_ = false;
  bool throttle_enabled_ = false;
  hema_drive_core::WheelSpeeds requested_;
  hema_drive_core::WheelSpeeds target_;
  hema_bicycle_backend::BicycleFeedback feedback_;
};

}  // namespace hema_hardware

#endif  // HEMA_HARDWARE__FAKE_BICYCLE_IO_HPP_
