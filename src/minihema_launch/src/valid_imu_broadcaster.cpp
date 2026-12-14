#include <algorithm>
#include <cmath>

#include "imu_sensor_broadcaster/imu_sensor_broadcaster.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace minihema_launch
{
class ValidImuBroadcaster : public imu_sensor_broadcaster::IMUSensorBroadcaster
{
public:
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    // The hardware marks every interface invalid when its sample is missing or stale.
    if (std::any_of(state_interfaces_.begin(), state_interfaces_.end(), [](const auto & state) {
      return !std::isfinite(state.get_value());
    })) {
      return controller_interface::return_type::OK;
    }
    return IMUSensorBroadcaster::update(time, period);
  }
};
} // namespace minihema_launch

PLUGINLIB_EXPORT_CLASS(minihema_launch::ValidImuBroadcaster, controller_interface::ControllerInterface)
