#!/usr/bin/env python3
"""Run the supervised yaw-rate trial using a separate command input."""

import argparse
import csv
import math
from pathlib import Path
import time

from observe_yaw_correction import FIELDS, YawObserver, wheel_factors


INPUT_TOPIC = '/yaw_trial/cmd_vel'
OUTPUT_TOPIC = '/diff_controller/cmd_vel_unstamped'
COMMAND_TIMEOUT = 0.25
IMU_TIMEOUT = 0.15
OUTPUT_FIELDS = (*FIELDS, 'yaw_gain', 'heading_gain', 'output_linear_m_s', 'output_yaw_rad_s',
                 'fault')
# Defaults from the floor A/B trials of 2026-12-14. 10 s straight (3 passes each): heading
# error 16.7 deg without correction, 3.4 deg with kp = ki = 1. 20 s straight measured with a
# tape (2 passes each): lateral error 34/15 cm without correction, 24/6 cm with limit 0.15
# (often saturated) and 6/7 cm with limit 0.25 (never saturated).
DEFAULT_KP = 1.0      # rad/s of correction per rad/s of yaw-rate error
DEFAULT_KI = 1.0      # rad/s of correction per rad of heading error (straight segments only)
DEFAULT_LIMIT = 0.25  # rad/s


class YawTrial:
    def __init__(self, factors, gain=DEFAULT_KP, ki=DEFAULT_KI, limit=DEFAULT_LIMIT):
        self.observer = YawObserver(factors, gain=gain, limit=limit, ki=ki)
        self.fault = ''

    def step(self, stamp, now, command, gyro):
        linear, yaw, received_at = command if command is not None else (0.0, 0.0, now)
        moving = abs(linear) > 0.01 or abs(yaw) > 0.03
        sample = gyro[:2] if gyro is not None and now - gyro[2] <= IMU_TIMEOUT else None
        row = self.observer.evaluate(stamp, linear, yaw, sample)
        if not self.fault:
            if not (math.isfinite(linear) and math.isfinite(yaw)):
                self.fault = 'invalid_command'
            elif abs(linear) > 0.16 or abs(yaw) > 0.35:
                self.fault = 'command_outside_trial_range'
            elif moving and now - received_at > COMMAND_TIMEOUT:
                self.fault = 'stale_command'
            elif moving and row['state'] != 'active':
                self.fault = row['state']

        if moving and not self.fault:
            row.update(output_linear_m_s=linear, output_yaw_rad_s=yaw + row['delta_yaw_rad_s'])
        else:
            row.update(delta_yaw_rad_s=0.0, delta_left_wheel_rad_s=0.0,
                       delta_right_wheel_rad_s=0.0, output_linear_m_s=0.0,
                       output_yaw_rad_s=0.0)
        row.update(yaw_gain=self.observer.gain, heading_gain=self.observer.ki, fault=self.fault)
        return row


def main():
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Twist
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, help='New CSV file')
    parser.add_argument('--controller-config', type=Path)
    parser.add_argument('--sem-correcao', action='store_true',
                        help='Run the reference pass with the same IMU and command watchdogs')
    parser.add_argument('--seconds', type=float, default=45.0)
    parser.add_argument('--kp', type=float, default=DEFAULT_KP,
                        help='Gain on the yaw-rate error (default %(default)s)')
    parser.add_argument('--ki', type=float, default=DEFAULT_KI,
                        help='Gain on the heading error, straight segments only (default %(default)s)')
    parser.add_argument('--limit', type=float, default=DEFAULT_LIMIT,
                        help='Largest yaw-rate correction in rad/s (default %(default)s)')
    args = parser.parse_args()
    if not (math.isfinite(args.seconds) and args.seconds > 0):
        parser.error('--seconds must be finite and positive')
    for name in ('kp', 'ki', 'limit'):
        value = getattr(args, name)
        if not (math.isfinite(value) and value >= 0):
            parser.error(f'--{name} must be finite and >= 0')
    if args.limit > 0.35:
        parser.error('--limit above 0.35 rad/s is outside the trial range')
    config = args.controller_config or (
        Path(get_package_share_directory('minihema_launch')) / 'config/controllers.yaml'
    )
    kp, ki = (0.0, 0.0) if args.sem_correcao else (args.kp, args.ki)
    trial = YawTrial(wheel_factors(yaml.safe_load(config.read_text())[
        'diff_controller']['ros__parameters']), gain=kp, ki=ki, limit=args.limit)
    fault_file = args.csv.with_suffix('.fault')
    if fault_file.exists():
        parser.error('The fault file already exists. Choose a new CSV path.')
    command = None
    gyro = None

    def receive_command(msg):
        nonlocal command
        command = (msg.linear.x, msg.angular.z, time.monotonic())

    def receive_imu(msg):
        nonlocal gyro
        if msg.header.frame_id == 'imu_link':
            stamp = msg.header.stamp
            # The physical imu_joint rotates by pi about Y, so +Z on the base is -Z on the IMU.
            gyro = (stamp.sec * 1_000_000_000 + stamp.nanosec,
                    -msg.angular_velocity.z, time.monotonic())

    with args.csv.open('x', newline='', encoding='utf-8', buffering=1) as output:
        writer = csv.DictWriter(output, fieldnames=OUTPUT_FIELDS)
        writer.writeheader()
        rclpy.init(args=[])
        node = rclpy.create_node('apply_yaw_correction')
        pub = node.create_publisher(Twist, OUTPUT_TOPIC, QoSProfile(depth=1))
        reported_fault = False

        def tick():
            nonlocal reported_fault
            row = trial.step(node.get_clock().now().nanoseconds, time.monotonic(), command, gyro)
            msg = Twist()
            msg.linear.x = row['output_linear_m_s']
            msg.angular.z = row['output_yaw_rad_s']
            if trial.fault and not reported_fault:
                pub.publish(msg)
                fault_file.write_text(trial.fault + '\n', encoding='utf-8')
                node.get_logger().error(f'Yaw trial stopped: {trial.fault}')
                reported_fault = True
            writer.writerow(row)
            pub.publish(msg)

        try:
            node.create_subscription(Twist, INPUT_TOPIC, receive_command, QoSProfile(depth=1))
            node.create_subscription(Imu, '/imu_broadcaster/imu', receive_imu, qos_profile_sensor_data)
            node.create_timer(0.05, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            deadline = time.monotonic() + args.seconds
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if rclpy.ok():
                pub.publish(Twist())
            node.destroy_node()
            rclpy.try_shutdown()
    return 1 if trial.fault else 0


if __name__ == '__main__':
    raise SystemExit(main())
