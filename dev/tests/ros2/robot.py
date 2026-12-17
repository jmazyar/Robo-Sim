"""Plain ROS 2 robots that know nothing about Robo-Sim, to test against.

`robot.py wheels` is a differential drive robot in a square room with a pillar.
`robot.py arm` is a 6-axis arm that takes joint trajectories.
Exits with 0 when the goal was reached.
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from trajectory_msgs.msg import JointTrajectory

GOAL = (3.0, 1.0)
PILLAR = (1.5, 0.4, 0.3)
ROOM = 5.0


def ray(x, y, a):
    """Distance from x, y in direction a to the pillar or a wall."""
    dx, dy = math.cos(a), math.sin(a)
    hits = [(s * ROOM - p) / d for p, d in ((x, dx), (y, dy)) for s in (1, -1) if d * s > 1e-9]
    px, py, r = PILLAR
    along = (px - x) * dx + (py - y) * dy
    off2 = (px - x) ** 2 + (py - y) ** 2 - along**2
    if along > 0 and off2 < r * r:
        hits.append(along - math.sqrt(r * r - off2))
    return min(hits)


class Wheels(Node):
    def __init__(self):
        super().__init__("wheeled_robot")
        self.x = self.y = self.yaw = 0.0
        self.cmd, self.cmd_at, self.closest = Twist(), 0.0, math.inf
        self.ticks, self.done = 0, False
        self.odom = self.create_publisher(Odometry, "odom", 10)
        self.scan = self.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.goal = self.create_publisher(PoseStamped, "goal_pose", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.create_timer(0.02, self.tick)

    def on_cmd(self, msg):
        self.cmd, self.cmd_at = msg, time.monotonic()

    def tick(self):
        dt, self.ticks = 0.02, self.ticks + 1
        if time.monotonic() - self.cmd_at < 0.5:
            self.yaw += self.cmd.angular.z * dt
            self.x += self.cmd.linear.x * math.cos(self.yaw) * dt
            self.y += self.cmd.linear.x * math.sin(self.yaw) * dt
        self.closest = min(self.closest, math.hypot(self.x - PILLAR[0], self.y - PILLAR[1]) - PILLAR[2])
        now = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, "odom", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        self.odom.publish(odom)
        if self.ticks % 5 == 0:
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = now, "laser"
            scan.angle_min, scan.angle_increment = -math.pi, math.tau / 360
            scan.angle_max = scan.angle_min + 359 * scan.angle_increment
            scan.range_min, scan.range_max = 0.1, 12.0
            scan.ranges = [ray(self.x, self.y, self.yaw - math.pi + i * math.tau / 360) for i in range(360)]
            self.scan.publish(scan)
        if self.ticks == 250:
            goal = PoseStamped()
            goal.header.frame_id = "odom"
            goal.pose.position.x, goal.pose.position.y = GOAL
            self.goal.publish(goal)
        off = math.hypot(self.x - GOAL[0], self.y - GOAL[1])
        if off < 0.1 and abs(self.cmd.linear.x) < 0.01:
            print(f"Reached the goal, {off:.3f} m off, closest to the pillar {self.closest:.2f} m")
            self.done = True


class Arm(Node):
    def __init__(self):
        super().__init__("arm_robot")
        self.names = [f"joint_{i}" for i in range(1, 7)]
        self.start = self.q = [0.0, 0.5, 1.4, 0.0, 1.2, 0.0]
        self.trajectory, self.ticks, self.done = None, 0, False
        self.states = self.create_publisher(JointState, "joint_states", 10)
        self.goal = self.create_publisher(PoseStamped, "goal_pose", 10)
        topic = "joint_trajectory_controller/joint_trajectory"
        self.create_subscription(JointTrajectory, topic, self.on_trajectory, 10)
        self.create_timer(0.02, self.tick)

    def on_trajectory(self, msg):
        assert list(msg.joint_names) == self.names
        self.trajectory, self.began, self.start = msg, time.monotonic(), self.q

    def tick(self):
        self.ticks += 1
        if self.trajectory:
            t = time.monotonic() - self.began
            t0, q0 = 0.0, self.start
            for p in self.trajectory.points:
                t1 = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
                if t < t1:
                    f = (t - t0) / (t1 - t0)
                    self.q = [a + (b - a) * f for a, b in zip(q0, p.positions)]
                    break
                t0, q0 = t1, list(p.positions)
            else:
                self.q = q0
                print(f"Finished a trajectory of {len(self.trajectory.points)} points in {t0:.2f} s")
                self.done = True
        msg = JointState(name=self.names, position=self.q)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.states.publish(msg)
        if self.ticks == 250:
            goal = PoseStamped()
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = 0.5, 0.2, 0.3
            goal.pose.orientation.y, goal.pose.orientation.w = 1.0, 0.0
            self.goal.publish(goal)


rclpy.init()
node = {"wheels": Wheels, "arm": Arm}[sys.argv[1]]()
end = time.monotonic() + 60
while not node.done and time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=1.0)
if not node.done:
    print("The goal was not reached")
sys.exit(0 if node.done else 1)
