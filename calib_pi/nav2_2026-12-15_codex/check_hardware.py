"""Observe stationary hardware and the real keyboard stop before navigation."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool

rclpy.init()
node = rclpy.create_node("codex_stationary_check")
counts, latest, values, gaps = {}, {}, {}, {}


def receive(key, msg):
    now = time.monotonic()
    if key in latest:
        gaps[key] = max(gaps.get(key, 0), now - latest[key])
    counts[key] = counts.get(key, 0) + 1
    latest[key], values[key] = now, msg


for key, kind, topic in (
    ("scan", LaserScan, "/scan"),
    ("imu", Imu, "/imu_broadcaster/imu"),
    ("odom", Odometry, "/odom"),
    ("joints", JointState, "/joint_states"),
    ("stop", Bool, "/parada/liberado"),
    ("controller", Twist, "/diff_controller/cmd_vel_unstamped"),
):
    node.create_subscription(kind, topic, lambda msg, key=key: receive(key, msg), qos_profile_sensor_data)
start = time.monotonic()
while time.monotonic() - start < 10:
    rclpy.spin_once(node, timeout_sec=0.05)
now = time.monotonic()
failures = []
for key, max_age in (("scan", 0.7), ("imu", 0.4), ("odom", 0.5), ("joints", 0.5), ("stop", 0.4), ("controller", 0.4)):
    age = now - latest.get(key, start)
    print(f"{key}: {counts.get(key, 0) / 10:.1f} Hz, age={age:.3f}s, max_gap={gaps.get(key, 0):.3f}s", flush=True)
    if key not in values or age > max_age or gaps.get(key, 0) > max_age:
        failures.append(f"{key}: missing or intermittent")
if "stop" in values and values["stop"].data:
    failures.append("keyboard must remain stopped during preparation")
if "controller" in values:
    cmd = values["controller"]
    if abs(cmd.linear.x) + abs(cmd.angular.z) > 1e-6:
        failures.append("controller is not receiving zero velocity")
if "odom" in values and abs(values["odom"].twist.twist.linear.x) > 0.01:
    failures.append("robot is not stationary")
if "joints" in values and not {"left_wheel_joint", "right_wheel_joint"}.issubset(values["joints"].name):
    failures.append("wheel joint names missing")
if "scan" in values:
    scan = values["scan"]
    corridor = []
    for i, distance in enumerate(scan.ranges):
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            angle = scan.angle_min + i * scan.angle_increment
            x, y = -distance * math.cos(angle), distance * math.sin(angle)
            if x > 0 and abs(y) < 0.20:
                corridor.append(x)
    clearance = min(corridor, default=0)
    print(f"Physical forward corridor (-x), width 40cm: clearance={clearance:.2f}m", flush=True)
    if clearance < 1.35:
        failures.append("less than 1.35m clear in the forward corridor")
node.destroy_node()
rclpy.shutdown()
if failures:
    raise SystemExit("REFUSED: " + "; ".join(failures))
print("STATIONARY CHECK PASSED: fresh sensors, keyboard stopped, controller receives zero", flush=True)
