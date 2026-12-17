"""A robot whose topics have other names than Robo-Sim expects."""
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

rclpy.init()
node = Node("other_names")
node.create_publisher(Odometry, "odometry/filtered", 10)
node.create_publisher(LaserScan, "front/scan", 10)
node.create_subscription(TwistStamped, "base/cmd_vel", lambda _: None, 10)
rclpy.spin(node)
