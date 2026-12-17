// Copyright 2026 LukaF275
// SPDX-License-Identifier: Apache-2.0

#include "hema_hardware/differential_drive_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace hema_hardware
{

namespace
{

using HardwareParameters = decltype(hardware_interface::HardwareInfo::hardware_parameters);

std::string required_parameter(const HardwareParameters & parameters, const std::string & name)
{
  const auto value = parameters.find(name);
  if (value == parameters.end() || value->second.empty()) {
    throw std::invalid_argument("missing hardware parameter '" + name + "'");
  }
  return value->second;
}

double numeric_parameter(
  const HardwareParameters & parameters, const std::string & name, double default_value)
{
  const auto value = parameters.find(name);
  if (value == parameters.end()) {
    return default_value;
  }
  std::size_t parsed = 0;
  const double result = std::stod(value->second, &parsed);
  if (parsed != value->second.size() || !std::isfinite(result)) {
    throw std::invalid_argument("hardware parameter '" + name + "' must be finite");
  }
  return result;
}

double required_numeric_parameter(
  const HardwareParameters & parameters, const std::string & name)
{
  if (parameters.find(name) == parameters.end()) {
    throw std::invalid_argument("missing hardware parameter '" + name + "'");
  }
  return numeric_parameter(parameters, name, 0.0);
}

int integer_parameter(const HardwareParameters & parameters, const std::string & name)
{
  const double value = required_numeric_parameter(parameters, name);
  if (std::floor(value) != value || value < 0.0 || value > 1000000.0) {
    throw std::invalid_argument("hardware parameter '" + name + "' must be a non-negative integer");
  }
  return static_cast<int>(value);
}

bool boolean_parameter(
  const HardwareParameters & parameters, const std::string & name, bool default_value)
{
  const auto value = parameters.find(name);
  if (value == parameters.end()) {
    return default_value;
  }
  if (value->second == "true" || value->second == "1") {
    return true;
  }
  if (value->second == "false" || value->second == "0") {
    return false;
  }
  throw std::invalid_argument("hardware parameter '" + name + "' must be true or false");
}

}  // namespace

hardware_interface::CallbackReturn DifferentialDriveHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  using hardware_interface::CallbackReturn;
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    const auto & parameters = info_.hardware_parameters;
    backend_name_ = required_parameter(parameters, "backend");
    if (backend_name_ != "bicycle_fake" && backend_name_ != "bicycle_analog") {
      throw std::invalid_argument(
              "backend '" + backend_name_ +
              "' is invalid; use bicycle_fake or bicycle_analog");
    }
    left_.name = required_parameter(parameters, "left_wheel_name");
    right_.name = required_parameter(parameters, "right_wheel_name");
    if (left_.name == right_.name || !validate_joint(left_.name) || !validate_joint(right_.name) ||
      info_.joints.size() != 2)
    {
      throw std::invalid_argument(
              "exactly two distinct wheel joints with velocity command and position/velocity "
              "state interfaces are required");
    }
    const bool physical = backend_name_ == "bicycle_analog";
    const auto backend_config = load_backend_config(physical);
    if (physical) {
      if (!boolean_parameter(parameters, "arm_hardware", false)) {
        throw std::invalid_argument(
                "bicycle_analog requires explicit arm_hardware=true");
      }
      io_ = std::make_unique<RaspberryBicycleIo>(
        load_raspberry_config(backend_config));
    } else {
      const double maximum_acceleration = numeric_parameter(
        parameters, "fake_maximum_acceleration_rad_s2", 20.0);
      auto fake = std::make_unique<FakeBicycleIo>(maximum_acceleration);
      fake_io_ = fake.get();
      io_ = std::move(fake);
    }
    backend_ = std::make_unique<hema_bicycle_backend::BicycleBackend>(
      backend_config, *io_);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger_, "Hardware configuration rejected: %s", error.what());
    return CallbackReturn::ERROR;
  }
  if (backend_name_ == "bicycle_fake") {
    RCLCPP_WARN(logger_, "Using bicycle_fake: no GPIO, PWM or physical motor is active");
  } else {
    RCLCPP_WARN(
      logger_, "bicycle_analog is armed: Linux GPIO and PWM will be accessed on configure");
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
DifferentialDriveHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.emplace_back(
    left_.name, hardware_interface::HW_IF_POSITION, &left_.position);
  interfaces.emplace_back(
    left_.name, hardware_interface::HW_IF_VELOCITY, &left_.velocity);
  interfaces.emplace_back(
    right_.name, hardware_interface::HW_IF_POSITION, &right_.position);
  interfaces.emplace_back(
    right_.name, hardware_interface::HW_IF_VELOCITY, &right_.velocity);
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
DifferentialDriveHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.emplace_back(
    left_.name, hardware_interface::HW_IF_VELOCITY, &left_.command);
  interfaces.emplace_back(
    right_.name, hardware_interface::HW_IF_VELOCITY, &right_.command);
  return interfaces;
}

hardware_interface::CallbackReturn DifferentialDriveHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!backend_ || !backend_->configure()) {
    RCLCPP_ERROR(logger_, "Failed to configure bicycle backend '%s'", backend_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DifferentialDriveHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  left_.command = 0.0;
  right_.command = 0.0;
  last_time_s_ = 0.0;
  if (!backend_ || !backend_->activate(last_time_s_)) {
    RCLCPP_ERROR(logger_, "Failed to activate bicycle backend '%s'", backend_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DifferentialDriveHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (backend_) {
    backend_->deactivate(last_time_s_);
  }
  left_.command = 0.0;
  right_.command = 0.0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DifferentialDriveHardware::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  if (!io_ || !backend_) {
    return hardware_interface::return_type::ERROR;
  }
  last_time_s_ = time.seconds();
  if (fake_io_) {
    fake_io_->advance(last_time_s_, std::max(0.0, period.seconds()));
  }
  const auto status = backend_->update(last_time_s_);
  const auto state = backend_->read_state();
  left_.position = state.left.position_rad;
  left_.velocity = state.left.velocity_rad_s;
  right_.position = state.right.position_rad;
  right_.velocity = state.right.velocity_rad_s;
  return backend_ok(status) ?
         hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

hardware_interface::return_type DifferentialDriveHardware::write(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  if (!io_ || !backend_) {
    return hardware_interface::return_type::ERROR;
  }
  last_time_s_ = time.seconds();
  const hema_drive_core::WheelSpeeds command{left_.command, right_.command};
  if (fake_io_) {
    fake_io_->set_requested_command(command);
  }
  const auto status = backend_->write_velocity(command, last_time_s_);
  return backend_ok(status) ?
         hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

bool DifferentialDriveHardware::validate_joint(const std::string & name) const
{
  const auto joint = std::find_if(
    info_.joints.begin(), info_.joints.end(),
    [&name](const auto & candidate) {return candidate.name == name;});
  if (joint == info_.joints.end() || joint->command_interfaces.size() != 1 ||
    joint->command_interfaces.front().name != hardware_interface::HW_IF_VELOCITY ||
    joint->state_interfaces.size() != 2)
  {
    return false;
  }
  const auto has_state = [&joint](const std::string & interface_name) {
      return std::any_of(
        joint->state_interfaces.begin(), joint->state_interfaces.end(),
        [&interface_name](const auto & interface) {return interface.name == interface_name;});
    };
  return has_state(hardware_interface::HW_IF_POSITION) &&
         has_state(hardware_interface::HW_IF_VELOCITY);
}

hema_bicycle_backend::BicycleBackendConfig
DifferentialDriveHardware::load_backend_config(bool physical) const
{
  const auto & parameters = info_.hardware_parameters;
  hema_bicycle_backend::BicycleBackendConfig config;
  config.calibration_validated = physical ?
    boolean_parameter(parameters, "calibration_validated", false) : true;
  config.brake_available = physical ?
    boolean_parameter(parameters, "brake_available", false) : false;
  config.command_timeout_s = numeric_parameter(parameters, "command_timeout_s", 0.5);
  config.startup_feedback_timeout_s = numeric_parameter(
    parameters, "startup_feedback_timeout_s", 0.5);
  config.feedback_timeout_s = numeric_parameter(parameters, "feedback_timeout_s", 0.5);
  config.reversal_stop_timeout_s = numeric_parameter(
    parameters, "reversal_stop_timeout_s", 2.0);
  config.stopped_confirm_s = numeric_parameter(parameters, "stopped_confirm_s", 0.1);
  config.reverse_settle_s = numeric_parameter(parameters, "reverse_settle_s", 0.1);
  config.stopped_speed_threshold_rad_s = numeric_parameter(
    parameters, "stopped_speed_threshold_rad_s", 0.2);
  if (physical) {
    config.maximum_speed_rad_s = {
      required_numeric_parameter(parameters, "left_maximum_speed_rad_s"),
      required_numeric_parameter(parameters, "right_maximum_speed_rad_s"),
    };
    config.left = {
      required_numeric_parameter(parameters, "left_minimum_drive_duty"),
      required_numeric_parameter(parameters, "left_duty_per_rad_s"),
      required_numeric_parameter(parameters, "left_maximum_duty"),
      boolean_parameter(parameters, "left_reverse_high_for_negative", false),
    };
    config.right = {
      required_numeric_parameter(parameters, "right_minimum_drive_duty"),
      required_numeric_parameter(parameters, "right_duty_per_rad_s"),
      required_numeric_parameter(parameters, "right_maximum_duty"),
      boolean_parameter(parameters, "right_reverse_high_for_negative", false),
    };
  } else {
    const double maximum_speed = numeric_parameter(parameters, "maximum_speed_rad_s", 12.0);
    config.maximum_speed_rad_s = {maximum_speed, maximum_speed};
    config.left = {0.1, 0.05, 0.8, true};
    config.right = {0.1, 0.05, 0.8, true};
  }
  return config;
}

RaspberryBicycleIoConfig DifferentialDriveHardware::load_raspberry_config(
  const hema_bicycle_backend::BicycleBackendConfig & backend_config) const
{
  const auto & parameters = info_.hardware_parameters;
  RaspberryBicycleIoConfig config;
  const auto gpio_chip = parameters.find("gpio_chip");
  const auto pwm_chip = parameters.find("pwm_chip");
  if (gpio_chip != parameters.end()) {
    config.gpio_chip = gpio_chip->second;
  }
  if (pwm_chip != parameters.end()) {
    config.pwm_chip = pwm_chip->second;
  }
  config.left_pwm_channel = integer_parameter(parameters, "left_pwm_channel");
  config.right_pwm_channel = integer_parameter(parameters, "right_pwm_channel");
  config.left_reverse_gpio = integer_parameter(parameters, "left_reverse_gpio");
  config.right_reverse_gpio = integer_parameter(parameters, "right_reverse_gpio");
  config.left_brake_gpio = integer_parameter(parameters, "left_brake_gpio");
  config.right_brake_gpio = integer_parameter(parameters, "right_brake_gpio");
  config.left_hall_gpio = integer_parameter(parameters, "left_hall_gpio");
  config.right_hall_gpio = integer_parameter(parameters, "right_hall_gpio");
  config.pwm_frequency_hz = integer_parameter(parameters, "pwm_frequency_hz");
  config.pulses_per_revolution = integer_parameter(parameters, "pulses_per_revolution");
  config.velocity_zero_timeout_s = numeric_parameter(
    parameters, "velocity_zero_timeout_s", backend_config.stopped_confirm_s);
  config.brake_available = backend_config.brake_available;
  config.brake_active_low = boolean_parameter(parameters, "brake_active_low", true);
  config.left_reverse_high_for_negative = backend_config.left.reverse_high_for_negative;
  config.right_reverse_high_for_negative = backend_config.right.reverse_high_for_negative;
  return config;
}

bool DifferentialDriveHardware::backend_ok(const hema_drive_core::BackendStatus & status)
{
  return status.state != hema_drive_core::BackendState::kFault;
}

}  // namespace hema_hardware

PLUGINLIB_EXPORT_CLASS(
  hema_hardware::DifferentialDriveHardware,
  hardware_interface::SystemInterface)
