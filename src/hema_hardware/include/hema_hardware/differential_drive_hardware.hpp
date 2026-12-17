// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#ifndef HEMA_HARDWARE__DIFFERENTIAL_DRIVE_HARDWARE_HPP_
#define HEMA_HARDWARE__DIFFERENTIAL_DRIVE_HARDWARE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hema_bicycle_backend/bicycle_backend.hpp"
#include "hema_hardware/fake_bicycle_io.hpp"
#include "hema_hardware/raspberry_bicycle_io.hpp"
#include "rclcpp/logger.hpp"

namespace hema_hardware
{

class DifferentialDriveHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Wheel
  {
    std::string name;
    double command = 0.0;
    double position = 0.0;
    double velocity = 0.0;
  };

  bool validate_joint(const std::string & name) const;
  hema_bicycle_backend::BicycleBackendConfig load_backend_config(bool physical) const;
  RaspberryBicycleIoConfig load_raspberry_config(
    const hema_bicycle_backend::BicycleBackendConfig & backend_config) const;
  static bool backend_ok(const hema_drive_core::BackendStatus & status);

  Wheel left_;
  Wheel right_;
  double last_time_s_ = 0.0;
  std::string backend_name_;
  std::unique_ptr<hema_bicycle_backend::BicycleIo> io_;
  FakeBicycleIo * fake_io_ = nullptr;
  std::unique_ptr<hema_bicycle_backend::BicycleBackend> backend_;
  rclcpp::Logger logger_{rclcpp::get_logger("DifferentialDriveHardware")};
};

}  // namespace hema_hardware

#endif  // HEMA_HARDWARE__DIFFERENTIAL_DRIVE_HARDWARE_HPP_
