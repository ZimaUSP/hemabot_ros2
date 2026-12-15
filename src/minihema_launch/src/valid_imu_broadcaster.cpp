#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "imu_sensor_broadcaster/imu_sensor_broadcaster.hpp"
#include "minihema_launch/gyro_bias_estimator.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace minihema_launch
{
/// IMU broadcaster that publishes only valid samples, with the gyro bias removed.
/**
 * The bias is measured whenever the joints in `bias_wheel_joints` are at rest (no motor PWM and
 * no encoder movement). With that list empty, the gyro is published as measured.
 */
class ValidImuBroadcaster : public imu_sensor_broadcaster::IMUSensorBroadcaster
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    const auto result = IMUSensorBroadcaster::on_init();
    if (result == controller_interface::CallbackReturn::SUCCESS)
    {
      auto_declare<std::vector<std::string>>("bias_wheel_joints", std::vector<std::string>{});
    }
    return result;
  }

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override
  {
    wheel_joints_ = get_node()->get_parameter("bias_wheel_joints").as_string_array();
    return IMUSensorBroadcaster::on_configure(previous_state);
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    // The wheel interfaces go after the IMU ones; update() relies on this order.
    auto config = IMUSensorBroadcaster::state_interface_configuration();
    for (const auto & joint : wheel_joints_)
    {
      config.names.push_back(joint + "/velocity");
      config.names.push_back(joint + "/pwm_count");
    }
    return config;
  }

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & /*period*/) override
  {
    const auto wheels_begin = state_interfaces_.end() - 2 * wheel_joints_.size();
    // The hardware marks every interface invalid when its sample is missing or stale.
    if (std::any_of(state_interfaces_.begin(), wheels_begin, [](const auto & state) {
      return !std::isfinite(state.get_value());
    })) {
      return controller_interface::return_type::OK;
    }

    if (!wheel_joints_.empty())
    {
      const bool wheels_at_rest = std::all_of(wheels_begin, state_interfaces_.end(),
        [](const auto & state) { return std::abs(state.get_value()) < 1e-3; });
      const bool had_bias = bias_.valid();
      if (bias_.update(imu_sensor_->get_angular_velocity(), wheels_at_rest) && !had_bias)
      {
        const auto & bias = bias_.bias();
        RCLCPP_INFO(get_node()->get_logger(),
          "Gyro bias measured at rest: x=%.5f y=%.5f z=%.5f rad/s", bias[0], bias[1], bias[2]);
      }
    }

    if (realtime_publisher_ && realtime_publisher_->trylock())
    {
      auto & msg = realtime_publisher_->msg_;
      msg.header.stamp = time;
      imu_sensor_->get_values_as_message(msg);
      const auto & bias = bias_.bias();
      msg.angular_velocity.x -= bias[0];
      msg.angular_velocity.y -= bias[1];
      msg.angular_velocity.z -= bias[2];
      realtime_publisher_->unlockAndPublish();
    }
    return controller_interface::return_type::OK;
  }

private:
  std::vector<std::string> wheel_joints_;
  GyroBiasEstimator bias_;
};
} // namespace minihema_launch

PLUGINLIB_EXPORT_CLASS(minihema_launch::ValidImuBroadcaster, controller_interface::ControllerInterface)
