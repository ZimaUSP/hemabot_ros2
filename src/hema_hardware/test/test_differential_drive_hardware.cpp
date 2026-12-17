// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hema_hardware/differential_drive_hardware.hpp"
#include "hema_hardware/raspberry_bicycle_io.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using hema_hardware::DifferentialDriveHardware;
using hema_hardware::HallEvents;
using hema_hardware::RaspberryBicycleIo;
using hema_hardware::RaspberryBicycleIoConfig;
using hema_hardware::RaspberryPlatform;

namespace
{

hardware_interface::InterfaceInfo interface(const std::string & name)
{
  hardware_interface::InterfaceInfo value;
  value.name = name;
  return value;
}

hardware_interface::ComponentInfo wheel(const std::string & name)
{
  hardware_interface::ComponentInfo value;
  value.name = name;
  value.type = "joint";
  value.command_interfaces = {interface(hardware_interface::HW_IF_VELOCITY)};
  value.state_interfaces = {
    interface(hardware_interface::HW_IF_POSITION),
    interface(hardware_interface::HW_IF_VELOCITY),
  };
  return value;
}

hardware_interface::HardwareInfo hardware_info(
  const std::string & backend, bool arm_hardware = false)
{
  hardware_interface::HardwareInfo info;
  info.name = "HemaHardwareTest";
  info.type = "system";
  info.hardware_class_type = "hema_hardware/DifferentialDriveHardware";
  info.hardware_parameters = {
    {"backend", backend},
    {"left_wheel_name", "left_wheel_joint"},
    {"right_wheel_name", "right_wheel_joint"},
    {"fake_maximum_acceleration_rad_s2", "20.0"},
  };
  info.joints = {wheel("left_wheel_joint"), wheel("right_wheel_joint")};
  if (backend == "bicycle_analog") {
    info.hardware_parameters.insert(
      {
        {"arm_hardware", arm_hardware ? "true" : "false"},
        {"calibration_validated", "true"},
        {"brake_available", "true"},
        {"left_maximum_speed_rad_s", "12.0"},
        {"right_maximum_speed_rad_s", "12.0"},
        {"left_minimum_drive_duty", "0.26"},
        {"right_minimum_drive_duty", "0.26"},
        {"left_duty_per_rad_s", "0.05"},
        {"right_duty_per_rad_s", "0.05"},
        {"left_maximum_duty", "0.8"},
        {"right_maximum_duty", "0.8"},
        {"left_reverse_high_for_negative", "true"},
        {"right_reverse_high_for_negative", "false"},
        {"left_pwm_channel", "0"},
        {"right_pwm_channel", "1"},
        {"left_reverse_gpio", "23"},
        {"right_reverse_gpio", "16"},
        {"left_brake_gpio", "24"},
        {"right_brake_gpio", "20"},
        {"left_hall_gpio", "25"},
        {"right_hall_gpio", "21"},
        {"pwm_frequency_hz", "5000"},
        {"pulses_per_revolution", "15"},
      });
  }
  return info;
}

rclcpp::Time time_from_seconds(double seconds)
{
  return rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
}

}  // namespace

class MockRaspberryPlatform : public RaspberryPlatform
{
public:
  bool configure(const RaspberryBicycleIoConfig & value) override
  {
    config = value;
    configured = configure_result;
    return configure_result;
  }

  bool write_outputs(
    double left, double right, bool left_reverse, bool right_reverse,
    bool brake) override
  {
    left_duty = left;
    right_duty = right;
    left_reverse_high = left_reverse;
    right_reverse_high = right_reverse;
    brake_requested = brake;
    ++write_count;
    return write_result;
  }

  bool read_hall_events(HallEvents & value) override
  {
    value = events;
    events = {};
    return read_result;
  }

  std::uint64_t monotonic_time_ns() const override
  {
    return now_ns;
  }

  void shutdown() override
  {
    shutdown_called = true;
  }

  RaspberryBicycleIoConfig config;
  HallEvents events;
  std::uint64_t now_ns = 1000000000ULL;
  double left_duty = 0.0;
  double right_duty = 0.0;
  bool left_reverse_high = false;
  bool right_reverse_high = false;
  bool brake_requested = false;
  bool configure_result = true;
  bool write_result = true;
  bool read_result = true;
  bool configured = false;
  bool shutdown_called = false;
  int write_count = 0;
};

RaspberryBicycleIoConfig raspberry_config()
{
  RaspberryBicycleIoConfig config;
  config.left_reverse_gpio = 23;
  config.right_reverse_gpio = 16;
  config.left_brake_gpio = 24;
  config.right_brake_gpio = 20;
  config.left_hall_gpio = 25;
  config.right_hall_gpio = 21;
  config.pwm_frequency_hz = 5000;
  config.pulses_per_revolution = 15;
  config.brake_available = true;
  config.left_reverse_high_for_negative = true;
  config.right_reverse_high_for_negative = false;
  return config;
}

TEST(DifferentialDriveHardware, PhysicalBicycleBackendRequiresExplicitArm)
{
  DifferentialDriveHardware hardware;
  EXPECT_EQ(hardware.on_init(hardware_info("bicycle_analog")), CallbackReturn::ERROR);
}

TEST(DifferentialDriveHardware, ArmedPhysicalBackendInitializesWithoutOpeningDevices)
{
  DifferentialDriveHardware hardware;
  EXPECT_EQ(
    hardware.on_init(hardware_info("bicycle_analog", true)),
    CallbackReturn::SUCCESS);
}

TEST(DifferentialDriveHardware, PluginDescriptionLoadsSystemInterface)
{
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
    "hardware_interface", "hardware_interface::SystemInterface");
  auto hardware = loader.createUniqueInstance(
    "hema_hardware/DifferentialDriveHardware");
  ASSERT_NE(hardware, nullptr);
}

TEST(DifferentialDriveHardware, FakeBackendExportsOnlyTwoWheelInterfaces)
{
  DifferentialDriveHardware hardware;
  ASSERT_EQ(hardware.on_init(hardware_info("bicycle_fake")), CallbackReturn::SUCCESS);
  const auto states = hardware.export_state_interfaces();
  const auto commands = hardware.export_command_interfaces();
  EXPECT_EQ(states.size(), 4U);
  EXPECT_EQ(commands.size(), 2U);
  EXPECT_EQ(commands[0].get_name(), "left_wheel_joint/velocity");
  EXPECT_EQ(commands[1].get_name(), "right_wheel_joint/velocity");
}

TEST(DifferentialDriveHardware, FakeLifecycleTracksVelocityAndPosition)
{
  DifferentialDriveHardware hardware;
  ASSERT_EQ(hardware.on_init(hardware_info("bicycle_fake")), CallbackReturn::SUCCESS);
  auto states = hardware.export_state_interfaces();
  auto commands = hardware.export_command_interfaces();
  const rclcpp_lifecycle::State previous;
  ASSERT_EQ(hardware.on_configure(previous), CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(previous), CallbackReturn::SUCCESS);

  commands[0].set_value(3.0);
  commands[1].set_value(3.0);
  const auto period = rclcpp::Duration::from_seconds(0.05);
  for (int cycle = 1; cycle <= 20; ++cycle) {
    const rclcpp::Time time = time_from_seconds(cycle * 0.05);
    ASSERT_EQ(hardware.write(time, period), return_type::OK);
    ASSERT_EQ(hardware.read(time, period), return_type::OK);
  }
  EXPECT_NEAR(states[1].get_value(), 3.0, 1e-9);
  EXPECT_NEAR(states[3].get_value(), 3.0, 1e-9);
  EXPECT_GT(states[0].get_value(), 2.0);
  EXPECT_GT(states[2].get_value(), 2.0);

  commands[0].set_value(0.0);
  commands[1].set_value(0.0);
  const rclcpp::Time stop_time = time_from_seconds(1.05);
  ASSERT_EQ(hardware.write(stop_time, period), return_type::OK);
  ASSERT_EQ(hardware.read(stop_time, period), return_type::OK);
  EXPECT_DOUBLE_EQ(states[1].get_value(), 2.0);
  EXPECT_DOUBLE_EQ(states[3].get_value(), 2.0);
  ASSERT_EQ(hardware.on_deactivate(previous), CallbackReturn::SUCCESS);
}

TEST(DifferentialDriveHardware, NonFiniteCommandReturnsError)
{
  DifferentialDriveHardware hardware;
  ASSERT_EQ(hardware.on_init(hardware_info("bicycle_fake")), CallbackReturn::SUCCESS);
  auto commands = hardware.export_command_interfaces();
  const rclcpp_lifecycle::State previous;
  ASSERT_EQ(hardware.on_configure(previous), CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(previous), CallbackReturn::SUCCESS);
  commands[0].set_value(std::nan(""));
  EXPECT_EQ(
    hardware.write(time_from_seconds(0.1), rclcpp::Duration::from_seconds(0.05)),
    return_type::ERROR);
}

TEST(RaspberryBicycleIo, AppliesOutputsAndConvertsHallEdges)
{
  auto platform = std::make_unique<MockRaspberryPlatform>();
  auto * observed = platform.get();
  RaspberryBicycleIo io(raspberry_config(), std::move(platform));
  ASSERT_TRUE(io.configure());

  hema_bicycle_backend::BicycleOutput output;
  output.throttle_enabled = true;
  output.left_throttle_duty = 0.3;
  output.right_throttle_duty = 0.4;
  output.left_reverse_high = true;
  output.right_reverse_high = true;
  ASSERT_TRUE(io.apply(output));
  EXPECT_DOUBLE_EQ(observed->left_duty, 0.3);
  EXPECT_DOUBLE_EQ(observed->right_duty, 0.4);
  EXPECT_TRUE(observed->left_reverse_high);
  EXPECT_TRUE(observed->right_reverse_high);

  observed->now_ns = 2000000000ULL;
  observed->events.left_rising_ns = {1500000000ULL, 1600000000ULL};
  observed->events.right_rising_ns = {1700000000ULL, 1800000000ULL};
  hema_bicycle_backend::BicycleFeedback feedback;
  ASSERT_TRUE(io.read(feedback, 10.0));
  const double radians_per_tick = 2.0 * std::acos(-1.0) / 15.0;
  EXPECT_NEAR(feedback.wheels.left.position_rad, -2.0 * radians_per_tick, 1e-12);
  EXPECT_NEAR(feedback.wheels.right.position_rad, 2.0 * radians_per_tick, 1e-12);
  EXPECT_NEAR(feedback.wheels.left.velocity_rad_s, 0.0, 1e-12);
  EXPECT_NEAR(feedback.wheels.right.velocity_rad_s, radians_per_tick / 0.1, 1e-12);
  EXPECT_NEAR(feedback.left_pulse_age_s, 0.4, 1e-12);
  EXPECT_NEAR(feedback.right_pulse_age_s, 0.2, 1e-12);
  EXPECT_TRUE(feedback.left_signal_valid);
  EXPECT_TRUE(feedback.right_signal_valid);

  io.shutdown();
  EXPECT_TRUE(observed->shutdown_called);
}

TEST(RaspberryBicycleIo, InvalidOrUnsafeConfigurationIsRejectedBeforePlatformAccess)
{
  auto config = raspberry_config();
  config.right_hall_gpio = config.left_hall_gpio;
  auto platform = std::make_unique<MockRaspberryPlatform>();
  auto * observed = platform.get();
  RaspberryBicycleIo io(config, std::move(platform));
  EXPECT_FALSE(io.configure());
  EXPECT_FALSE(observed->configured);
}
