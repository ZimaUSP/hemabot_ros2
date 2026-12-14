#include "minihema_launch/mpu6050_hardware_interface.hpp"

namespace minihema_launch
{

MPU6050Hardware::MPU6050Hardware()
	: logger_(rclcpp::get_logger("MPU6050Hardware"))
{}

CallbackReturn MPU6050Hardware::on_init(const hardware_interface::HardwareInfo & info)
{
	if (hardware_interface::SensorInterface::on_init(info) != CallbackReturn::SUCCESS)
	{
		return CallbackReturn::ERROR;
	}

	RCLCPP_INFO(logger_, "Initializing...");

	RCLCPP_INFO(logger_, "Finished initialization");
	
	return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MPU6050Hardware::export_state_interfaces()
{
	// Set up the MPU6050 state interfaces
	
	std::vector<hardware_interface::StateInterface> state_interfaces;

	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[0].name, &orientation.x));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[1].name, &orientation.y));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[2].name, &orientation.z));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[3].name, &orientation.w));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[4].name, &angular_vel_x));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[5].name, &angular_vel_y));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[6].name, &angular_vel_z));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[7].name, &linear_accel_x));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[8].name, &linear_accel_y));
	state_interfaces.emplace_back(hardware_interface::StateInterface(info_.sensors[0].name, info_.sensors[0].state_interfaces[9].name, &linear_accel_z));

	return state_interfaces;
}

CallbackReturn MPU6050Hardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
	RCLCPP_INFO(logger_, "Starting controller ...");

	return CallbackReturn::SUCCESS;
}

CallbackReturn MPU6050Hardware::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
	RCLCPP_INFO(logger_, "Stopping Controller...");
	
	return CallbackReturn::SUCCESS;
}

return_type MPU6050Hardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
	MPU6050::Sample sample;
	if (!device_.getLatestSample(sample)) {
		orientation = {kInvalid, kInvalid, kInvalid, kInvalid};
		angular_vel_x = angular_vel_y = angular_vel_z = kInvalid;
		linear_accel_x = linear_accel_y = linear_accel_z = kInvalid;
		imu_unavailable_ = true;
		RCLCPP_WARN_THROTTLE(logger_, steady_clock_, 5000,
			"MPU6050 has no fresh I2C sample at 0x68; suppressing IMU publication");
		return return_type::OK;
	}
	if (imu_unavailable_) {
		RCLCPP_INFO(logger_, "MPU6050 I2C readings resumed at 0x68");
		imu_unavailable_ = false;
	}

	// Assign values to the state interfaces
	// Orientation, angular velocity and linear acceleration conform the East North Up (ENU) coordinate frame
	// convention (https://www.ros.org/reps/rep-0103.html) required by the robot_localization package
	const auto quat = device_.getQuat(sample.angles);
	orientation.x = quat.y;
	orientation.y = quat.x;
	orientation.z = quat.z;
	orientation.w = quat.w;
	angular_vel_x = sample.gyro[1];
	angular_vel_y = sample.gyro[0];
	angular_vel_z = sample.gyro[2];
	linear_accel_x = sample.accel[1];
	linear_accel_y = sample.accel[0];
	linear_accel_z = sample.accel[2];

	return return_type::OK;
}

} // namespace minihema_launch

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
	minihema_launch::MPU6050Hardware,
	hardware_interface::SensorInterface)
