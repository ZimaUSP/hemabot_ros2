"""Set the exact initial pose hardcoded in the handoff's simulated robot."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

rclpy.init()
node = rclpy.create_node("set_sim_pose")
pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
deadline = time.monotonic() + 8
while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
if pub.get_subscription_count() == 0:
    raise RuntimeError("AMCL is not subscribing to initialpose")
pose = PoseWithCovarianceStamped()
pose.header.frame_id = "map"
pose.pose.pose.position.x = 0.25
pose.pose.pose.position.y = -0.44
pose.pose.pose.orientation.z = math.sin(-0.066 / 2)
pose.pose.pose.orientation.w = math.cos(-0.066 / 2)
pose.pose.covariance[0] = pose.pose.covariance[7] = 0.0025
pose.pose.covariance[35] = 0.0025
pose.header.stamp = node.get_clock().now().to_msg()
pub.publish(pose)
deadline = time.monotonic() + 4
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
print("Simulated initial pose: x=0.25, y=-0.44, yaw=-0.066 rad")
node.destroy_node()
rclpy.shutdown()
