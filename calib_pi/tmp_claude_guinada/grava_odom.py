#!/usr/bin/env python3
"""Grava stamp e velocidade linear de /diff_controller/odom por N segundos."""
import sys, time
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node = rclpy.create_node('grava_odom')
out = open(sys.argv[1], 'x')
out.write('stamp_ns,linear_m_s\n')
def cb(m):
    out.write(f'{m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec},{m.twist.twist.linear.x}\n')
node.create_subscription(Odometry, '/diff_controller/odom', cb, qos_profile_sensor_data)
fim = time.monotonic() + float(sys.argv[2])
while time.monotonic() < fim:
    rclpy.spin_once(node, timeout_sec=0.1)
out.close()
