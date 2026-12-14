#ifndef _MINIHEMA_LAUNCH__MPU6050_HARDWARE_HPP_
#define _MINIHEMA_LAUNCH__MPU6050_HARDWARE_HPP_

#include <limits>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/sensor_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "mpu6050_lib.h"

using hardware_interface::return_type;
using hardware_interface::CallbackReturn;

namespace minihema_launch
{

class MPU6050Hardware : public hardware_interface::SensorInterface
{
  public:
    MPU6050Hardware();

    CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  private:
    static constexpr double kInvalid = std::numeric_limits<double>::quiet_NaN();
    Quaternion orientation{kInvalid, kInvalid, kInvalid, kInvalid};
    double angular_vel_x{kInvalid};
    double angular_vel_y{kInvalid};
    double angular_vel_z{kInvalid};
    double linear_accel_x{kInvalid};
    double linear_accel_y{kInvalid};
    double linear_accel_z{kInvalid};
    MPU6050 device_{0x68};
    bool imu_unavailable_{false};
    rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
    rclcpp::Logger logger_;
};

} // namespace minihema_launch

#endif
