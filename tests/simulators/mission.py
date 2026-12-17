"""Sends the robot in Gazebo to a goal, and waits until it is there."""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

goal = [float(v) for v in sys.argv[1].split(",")]
rclpy.init()
node = rclpy.create_node("mission")
state = {}
node.create_subscription(Odometry, "odom", lambda m: state.update(odom=m), 10)
node.create_subscription(LaserScan, "scan", lambda m: state.update(scan=m), 10)
send = node.create_publisher(PoseStamped, "goal_pose", 10)

end = time.time() + float(sys.argv[2])
sent = 0.0
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.2)
    if len(state) < 2:
        continue
    if not sent:
        # The bridges need a moment to find each other.
        time.sleep(3)
        pose = PoseStamped()
        pose.header.frame_id = "odom"
        pose.pose.position.x, pose.pose.position.y = goal
        pose.pose.orientation.w = 1.0
        send.publish(pose)
        sent = time.time()
        print("goal sent", flush=True)
    p = state["odom"].pose.pose.position
    off = math.hypot(p.x - goal[0], p.y - goal[1])
    if off < 0.25:
        print(f"ok      arrived after {time.time() - sent:.0f} s, {off * 100:.0f} cm off")
        sys.exit(0)
p = state["odom"].pose.pose.position if "odom" in state else None
sys.exit(f"it did not arrive: {p}")
