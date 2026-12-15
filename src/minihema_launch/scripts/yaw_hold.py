#!/usr/bin/env python3
"""Heading hold with the IMU, between twist_mux and the diff drive controller.

Subscribes to the twist_mux output (~/cmd_vel_in) and the IMU, and republishes each command
on ~/cmd_vel_out with a yaw-rate correction (see YawObserver in observe_yaw_correction.py):

    correction = kp * (commanded - measured yaw rate) + ki * heading error

The heading error only builds up while the command is straight, so the robot keeps the
heading it had when it started going straight. Linear speed is never changed.

Safety:
- One output per input message, nothing else: if the commands stop, the diff drive
  controller stops the robot through its own timeout, as without this node.
- Without a fresh IMU sample or before the gyro bias is known, commands pass through
  unchanged (as without this node). A non-finite command is replaced by zero.
- The gyro bias is measured while the robot is stopped and refreshed at every start.

Parameters (can be changed at runtime with `ros2 param set /yaw_hold ...`):
  enabled (true), kp (1.0), ki (1.0), limit (0.25 rad/s), imu_yaw_sign (-1.0: the imu_joint
  rotates the IMU by pi about Y, so +Z of the base is -Z of the IMU), controller_config.
"""

import math
from pathlib import Path
import time

from observe_yaw_correction import YawObserver, wheel_factors

COMMAND_TIMEOUT = 0.25  # s without commands before the rest (bias) sampling takes over
IMU_TIMEOUT = 0.15      # s: older IMU samples are not used


class YawHold:
    """ROS-free core, so it can be tested without a robot."""

    def __init__(self, observer, enabled=True):
        self.observer = observer
        self.enabled = enabled
        self.last_command = None

    @staticmethod
    def _fresh(gyro, now):
        return gyro[:2] if gyro is not None and now - gyro[2] <= IMU_TIMEOUT else None

    def on_command(self, stamp, now, linear, yaw, gyro):
        """Return (linear, yaw, row) to publish for one incoming command."""
        self.last_command = now
        row = self.observer.evaluate(stamp, linear, yaw, self._fresh(gyro, now))
        if not (math.isfinite(linear) and math.isfinite(yaw)):
            return 0.0, 0.0, row
        if not self.enabled or row['state'] != 'active':
            return linear, yaw, row
        return linear, yaw + row['delta_yaw_rad_s'], row

    def on_timer(self, stamp, now, gyro):
        """Feed the observer while no commands arrive, so it can measure the gyro bias."""
        if self.last_command is not None and now - self.last_command <= COMMAND_TIMEOUT:
            return None
        return self.observer.evaluate(stamp, 0.0, 0.0, self._fresh(gyro, now))


def main():
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Twist, Vector3Stamped
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    import yaml

    rclpy.init()
    node = rclpy.create_node('yaw_hold')
    default_config = str(Path(get_package_share_directory('minihema_launch')) /
                         'config/controllers.yaml')
    enabled = node.declare_parameter('enabled', True).value
    kp = node.declare_parameter('kp', 1.0).value
    ki = node.declare_parameter('ki', 1.0).value
    limit = node.declare_parameter('limit', 0.25).value
    imu_yaw_sign = node.declare_parameter('imu_yaw_sign', -1.0).value
    config = node.declare_parameter('controller_config', default_config).value
    factors = wheel_factors(yaml.safe_load(Path(config).read_text())[
        'diff_controller']['ros__parameters'])
    hold = YawHold(YawObserver(factors, gain=kp, limit=limit, ki=ki, track_bias=True),
                   enabled=enabled)
    gyro = None
    last_warning = {'state': None}

    def on_parameters(params):
        values = {p.name: p.value for p in params}
        for name in ('kp', 'ki', 'limit'):
            if name in values and not (isinstance(values[name], float) and
                                       math.isfinite(values[name]) and values[name] >= 0):
                return SetParametersResult(successful=False, reason=f'{name} must be a float >= 0')
        if 'limit' in values and values['limit'] > 0.5:
            return SetParametersResult(successful=False, reason='limit must be <= 0.5 rad/s')
        if 'enabled' in values:
            hold.enabled = bool(values['enabled'])
        hold.observer.gain = values.get('kp', hold.observer.gain)
        hold.observer.ki = values.get('ki', hold.observer.ki)
        hold.observer.limit = values.get('limit', hold.observer.limit)
        node.get_logger().info(
            f'enabled={hold.enabled} kp={hold.observer.gain} ki={hold.observer.ki} '
            f'limit={hold.observer.limit}')
        return SetParametersResult(successful=True)

    node.add_on_set_parameters_callback(on_parameters)
    pub = node.create_publisher(Twist, '~/cmd_vel_out', QoSProfile(depth=1))
    debug = node.create_publisher(Vector3Stamped, '~/correction', QoSProfile(depth=1))

    def receive_imu(msg):
        nonlocal gyro
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        gyro = (stamp, imu_yaw_sign * msg.angular_velocity.z, time.monotonic())

    def receive_command(msg):
        now_ns = node.get_clock().now().nanoseconds
        linear, yaw, row = hold.on_command(now_ns, time.monotonic(), msg.linear.x,
                                           msg.angular.z, gyro)
        out = Twist()
        out.linear.x, out.angular.z = linear, yaw
        pub.publish(out)
        info = Vector3Stamped()
        info.header.stamp = node.get_clock().now().to_msg()
        info.vector.x = yaw - msg.angular.z if math.isfinite(msg.angular.z) else 0.0
        info.vector.y = row.get('heading_error_rad') or 0.0
        info.vector.z = row.get('filtered_yaw_rad_s') or 0.0
        debug.publish(info)
        moving = abs(linear) > 0.01 or abs(yaw) > 0.03
        state = row['state'] if moving and hold.enabled else None
        if state not in (None, 'active') and state != last_warning['state']:
            node.get_logger().warning(f'Moving without yaw correction: {state}')
        last_warning['state'] = state

    def tick():
        hold.on_timer(node.get_clock().now().nanoseconds, time.monotonic(), gyro)

    node.create_subscription(Imu, '/imu_broadcaster/imu', receive_imu, qos_profile_sensor_data)
    node.create_subscription(Twist, '~/cmd_vel_in', receive_command, QoSProfile(depth=1))
    node.create_timer(0.05, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
    node.get_logger().info(
        f'Yaw hold ready: enabled={enabled} kp={kp} ki={ki} limit={limit} '
        f'imu_yaw_sign={imu_yaw_sign}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
