// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#ifndef HEMA_BICYCLE_BACKEND__BICYCLE_BACKEND_HPP_
#define HEMA_BICYCLE_BACKEND__BICYCLE_BACKEND_HPP_

#include "hema_drive_core/drive_backend.hpp"

namespace hema_bicycle_backend
{

struct WheelCalibration
{
  double minimum_drive_duty = 0.0;
  double duty_per_rad_s = 0.0;
  double maximum_duty = 0.0;
  bool reverse_high_for_negative = false;
};

struct BicycleBackendConfig
{
  bool calibration_validated = false;
  bool brake_available = false;
  double command_timeout_s = 0.5;
  double startup_feedback_timeout_s = 1.0;
  double feedback_timeout_s = 0.5;
  double reversal_stop_timeout_s = 2.0;
  double stopped_confirm_s = 0.3;
  double reverse_settle_s = 0.1;
  double stopped_speed_threshold_rad_s = 0.2;
  double command_stop_threshold_rad_s = 1e-3;
  hema_drive_core::WheelSpeeds maximum_speed_rad_s;
  WheelCalibration left;
  WheelCalibration right;
};

struct BicycleOutput
{
  bool throttle_enabled = false;
  double left_throttle_duty = 0.0;
  double right_throttle_duty = 0.0;
  bool left_reverse_high = false;
  bool right_reverse_high = false;
  bool brake_requested = false;
};

struct BicycleFeedback
{
  hema_drive_core::DriveState wheels;
  double left_pulse_age_s = 0.0;
  double right_pulse_age_s = 0.0;
  bool left_signal_valid = false;
  bool right_signal_valid = false;
};

class BicycleIo
{
public:
  virtual ~BicycleIo() = default;
  virtual bool configure() = 0;
  virtual bool read(BicycleFeedback & feedback, double now_s) = 0;
  virtual bool apply(const BicycleOutput & output) = 0;
  virtual void shutdown() = 0;
};

class BicycleBackend : public hema_drive_core::DriveBackend
{
public:
  BicycleBackend(const BicycleBackendConfig & config, BicycleIo & io);

  bool configure() override;
  bool activate(double now_s) override;
  hema_drive_core::DriveState read_state() const override;
  hema_drive_core::BackendStatus write_velocity(
    const hema_drive_core::WheelSpeeds & command, double now_s) override;
  hema_drive_core::BackendStatus update(double now_s) override;
  void stop(hema_drive_core::StopReason reason, double now_s) override;
  void deactivate(double now_s) override;
  hema_drive_core::BackendStatus status() const override;
  hema_drive_core::BackendCapabilities capabilities() const override;

private:
  bool valid_config() const;
  bool valid_time(double now_s) const;
  bool direction_change_requested() const;
  bool feedback_fresh(
    const hema_drive_core::WheelFeedback & wheel, bool signal_valid,
    double command, double now_s) const;
  bool wheels_stopped() const;
  double throttle_for(double speed, const WheelCalibration & calibration) const;
  BicycleOutput safe_output() const;
  BicycleOutput drive_output() const;
  bool apply(const BicycleOutput & output);
  void start_driving(double now_s);
  void set_fault(hema_drive_core::FaultCode fault, hema_drive_core::StopReason reason);

  BicycleBackendConfig config_;
  BicycleIo & io_;
  hema_drive_core::BackendStatus status_;
  BicycleFeedback feedback_;
  hema_drive_core::WheelSpeeds command_;
  double command_time_s_ = 0.0;
  double drive_start_s_ = 0.0;
  double transition_start_s_ = 0.0;
  bool command_active_ = false;
  bool io_configured_ = false;
  bool left_negative_ = false;
  bool right_negative_ = false;
  bool desired_left_negative_ = false;
  bool desired_right_negative_ = false;
};

}  // namespace hema_bicycle_backend

#endif  // HEMA_BICYCLE_BACKEND__BICYCLE_BACKEND_HPP_
