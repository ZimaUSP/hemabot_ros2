#!/usr/bin/env python3
"""Record the gyro and wheel odometry yaw rates on a common ROS timeline."""

import argparse
import csv
import math
from pathlib import Path
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', type=Path, help='New CSV file')
    parser.add_argument(
        '--base-z', type=float, nargs=3, required=True, metavar=('X', 'Y', 'Z'),
        help='Upward axis of the robot expressed in the published IMU axes',
    )
    parser.add_argument('--seconds', type=float, default=30.0)
    args = parser.parse_args()
    norm = math.hypot(*args.base_z)
    if not math.isfinite(norm) or norm == 0:
        parser.error('--base-z must be a finite, nonzero vector')
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    base_z = [value / norm for value in args.base_z]

    with args.csv.open('x', newline='', encoding='utf-8') as output:
        writer = csv.writer(output)
        writer.writerow([
            'source', 'stamp_ns', 'frame_id', 'yaw_rate_rad_s', 'gyro_x', 'gyro_y', 'gyro_z',
        ])
        counts = {'imu': 0, 'odom': 0}

        def write_sample(source, stamp, frame, yaw_rate, gyro=('', '', '')):
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            if stamp_ns <= 0 or not math.isfinite(yaw_rate):
                return
            writer.writerow([source, stamp_ns, frame, yaw_rate, *gyro])
            counts[source] += 1
            if counts[source] == 1:
                print(f'{source}: recebendo em {frame}', flush=True)

        def receive_imu(msg):
            gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
            yaw_rate = sum(value * axis for value, axis in zip(gyro, base_z))
            write_sample('imu', msg.header.stamp, msg.header.frame_id, yaw_rate, gyro)

        def receive_odom(msg):
            write_sample(
                'odom', msg.header.stamp, msg.child_frame_id, msg.twist.twist.angular.z,
            )

        rclpy.init(args=[])
        node = rclpy.create_node('record_yaw_comparison')
        try:
            node.create_subscription(Imu, '/imu_broadcaster/imu', receive_imu, qos_profile_sensor_data)
            node.create_subscription(
                Odometry, '/diff_controller/odom', receive_odom, qos_profile_sensor_data,
            )
            deadline = time.monotonic() + args.seconds
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=min(0.2, max(0, deadline - time.monotonic())))
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()

    print(f'{args.csv} | IMU {counts["imu"]} | odometria {counts["odom"]}')
    return 0 if all(counts.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
