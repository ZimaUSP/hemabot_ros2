// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "hema_bicycle_backend/bicycle_backend.hpp"

using hema_bicycle_backend::BicycleBackend;
using hema_bicycle_backend::BicycleBackendConfig;
using hema_bicycle_backend::BicycleFeedback;
using hema_bicycle_backend::BicycleIo;
using hema_bicycle_backend::BicycleOutput;
using hema_bicycle_backend::WheelCalibration;
using hema_drive_core::BackendState;
using hema_drive_core::FaultCode;
using hema_drive_core::StopReason;

namespace
{

class FakeIo : public BicycleIo
{
public:
  bool configure() override
  {
    configure_called = true;
    return configure_ok;
  }

  bool read(BicycleFeedback & value, double /*now_s*/) override
  {
    value = feedback;
    return read_ok;
  }

  bool apply(const BicycleOutput & value) override
  {
    outputs.push_back(value);
    return apply_ok;
  }

  void shutdown() override
  {
    shutdown_called = true;
  }

  const BicycleOutput & output() const
  {
    return outputs.back();
  }

  bool configure_ok = true;
  bool read_ok = true;
  bool apply_ok = true;
  bool configure_called = false;
  bool shutdown_called = false;
  BicycleFeedback feedback;
  std::vector<BicycleOutput> outputs;
};

BicycleBackendConfig valid_config()
{
  BicycleBackendConfig config;
  config.calibration_validated = true;
  config.command_timeout_s = 0.5;
  config.startup_feedback_timeout_s = 0.3;
  config.feedback_timeout_s = 0.2;
  config.reversal_stop_timeout_s = 0.4;
  config.stopped_confirm_s = 0.1;
  config.reverse_settle_s = 0.1;
  config.stopped_speed_threshold_rad_s = 0.2;
  config.maximum_speed_rad_s = {10.0, 10.0};
  config.left = WheelCalibration{0.2, 0.05, 0.8, true};
  config.right = WheelCalibration{0.2, 0.05, 0.8, true};
  return config;
}

void configure_and_activate(BicycleBackend & backend)
{
  ASSERT_TRUE(backend.configure());
  ASSERT_TRUE(backend.activate(0.0));
}

void set_stopped_feedback(FakeIo & io, double now_s)
{
  io.feedback.left_signal_valid = true;
  io.feedback.right_signal_valid = true;
  io.feedback.left_pulse_age_s = 0.2;
  io.feedback.right_pulse_age_s = 0.2;
  io.feedback.wheels.left = {0.0, 0.0, now_s, true};
  io.feedback.wheels.right = {0.0, 0.0, now_s, true};
}

}  // namespace

TEST(BicycleBackend, PendingCalibrationBlocksBeforeIoIsTouched)
{
  FakeIo io;
  auto config = valid_config();
  config.calibration_validated = false;
  BicycleBackend backend(config, io);

  EXPECT_FALSE(backend.configure());
  EXPECT_EQ(backend.status().fault, FaultCode::kNotCalibrated);
  EXPECT_FALSE(io.configure_called);
  EXPECT_TRUE(io.outputs.empty());
}

TEST(BicycleBackend, ActivationStartsWithThrottleDisabled)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  configure_and_activate(backend);

  EXPECT_EQ(backend.status().state, BackendState::kStopped);
  EXPECT_FALSE(io.output().throttle_enabled);
  EXPECT_DOUBLE_EQ(io.output().left_throttle_duty, 0.0);
  EXPECT_DOUBLE_EQ(io.output().right_throttle_duty, 0.0);
}

TEST(BicycleBackend, WheelLimitPreservesCurvatureAndBoundsThrottle)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  configure_and_activate(backend);

  backend.write_velocity({20.0, 10.0}, 0.0);

  ASSERT_EQ(backend.status().state, BackendState::kDriving);
  EXPECT_TRUE(io.output().throttle_enabled);
  EXPECT_DOUBLE_EQ(io.output().left_throttle_duty, 0.5);
  EXPECT_DOUBLE_EQ(io.output().right_throttle_duty, 0.25);
}

TEST(BicycleBackend, CommandTimeoutStopsThrottle)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  configure_and_activate(backend);
  backend.write_velocity({3.0, 3.0}, 0.0);

  const auto status = backend.update(0.5);

  EXPECT_EQ(status.state, BackendState::kStopped);
  EXPECT_EQ(status.last_stop, StopReason::kCommandTimeout);
  EXPECT_FALSE(io.output().throttle_enabled);
}

TEST(BicycleBackend, MissingHallFeedbackBecomesSafeFault)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  configure_and_activate(backend);
  backend.write_velocity({3.0, 3.0}, 0.0);
  io.feedback.left_signal_valid = true;
  io.feedback.right_signal_valid = true;

  const auto status = backend.update(0.31);

  EXPECT_EQ(status.state, BackendState::kFault);
  EXPECT_EQ(status.fault, FaultCode::kFeedbackLost);
  EXPECT_FALSE(io.output().throttle_enabled);
}

TEST(BicycleBackend, ReversalWaitsForStopAndDirectionSettle)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  configure_and_activate(backend);
  backend.write_velocity({2.0, 2.0}, 0.0);

  auto status = backend.write_velocity({-2.0, -2.0}, 0.1);
  EXPECT_EQ(status.state, BackendState::kWaitingForStop);
  EXPECT_FALSE(io.output().throttle_enabled);
  EXPECT_FALSE(io.output().left_reverse_high);

  set_stopped_feedback(io, 0.2);
  status = backend.update(0.2);
  EXPECT_EQ(status.state, BackendState::kDirectionSettling);
  EXPECT_TRUE(io.output().left_reverse_high);
  EXPECT_FALSE(io.output().throttle_enabled);

  status = backend.update(0.31);
  EXPECT_EQ(status.state, BackendState::kDriving);
  EXPECT_TRUE(io.output().left_reverse_high);
  EXPECT_TRUE(io.output().throttle_enabled);
}

TEST(BicycleBackend, ReversalThatNeverStopsBecomesFault)
{
  FakeIo io;
  auto config = valid_config();
  config.command_timeout_s = 2.0;
  BicycleBackend backend(config, io);
  configure_and_activate(backend);
  backend.write_velocity({2.0, 2.0}, 0.0);
  backend.write_velocity({-2.0, -2.0}, 0.1);
  io.feedback.left_signal_valid = true;
  io.feedback.right_signal_valid = true;

  const auto status = backend.update(0.51);

  EXPECT_EQ(status.state, BackendState::kFault);
  EXPECT_EQ(status.fault, FaultCode::kReversalTimeout);
  EXPECT_FALSE(io.output().throttle_enabled);
}

TEST(BicycleBackend, NonFiniteCommandBecomesFault)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  configure_and_activate(backend);

  const auto status = backend.write_velocity(
    {std::numeric_limits<double>::quiet_NaN(), 1.0}, 0.0);

  EXPECT_EQ(status.fault, FaultCode::kInvalidCommand);
  EXPECT_FALSE(io.output().throttle_enabled);
}

TEST(BicycleBackend, CurrentHardwareDoesNotClaimBrakeOrMeasuredDirection)
{
  FakeIo io;
  BicycleBackend backend(valid_config(), io);
  const auto capabilities = backend.capabilities();
  EXPECT_FALSE(capabilities.brake_available);
  EXPECT_FALSE(capabilities.direction_measured);
  EXPECT_FALSE(capabilities.wheel_current_available);
}
