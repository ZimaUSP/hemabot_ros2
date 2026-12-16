// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hema_hardware/differential_drive_hardware.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using hema_hardware::DifferentialDriveHardware;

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

hardware_interface::HardwareInfo hardware_info(const std::string & backend)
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
  return info;
}

rclcpp::Time time_from_seconds(double seconds)
{
  return rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
}

}  // namespace

TEST(DifferentialDriveHardware, PhysicalBicycleBackendIsExplicitlyBlocked)
{
  DifferentialDriveHardware hardware;
  EXPECT_EQ(hardware.on_init(hardware_info("bicycle_analog")), CallbackReturn::ERROR);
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
