"""A Unitree robot as its ROS 2 side looks: it obeys unitree_api requests and
reports unitree_go sport states. It uses Unitree's own message definitions."""
import json
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

MODEL = sys.argv[1]
REQUESTS, STATE, MOVE = {
    "go2": ("/api/sport/request", "/sportmodestate", 1008),
    "g1": ("/api/sport/request", "/odommodestate", 7105),
    "h1": ("/api/loco/request", "/odommodestate", 8105),
}[MODEL]
GOAL = (3.0, 1.0)

x = y = yaw = 0.0
v = (0.0, 0.0, 0.0)
until = 0.0
seen = set()


def on_request(r):
    global v, until
    api = r.header.identity.api_id
    seen.add(api)
    if api == MOVE:
        p = json.loads(r.parameter)
        v = tuple(p["velocity"]) if "velocity" in p else (p["x"], p["y"], p["z"])
        until = time.time() + p.get("duration", 1.0)
    elif api == 1003:
        v = (0.0, 0.0, 0.0)


rclpy.init()
node = rclpy.create_node("unitree")
node.create_subscription(Request, REQUESTS, on_request, 10)
state = node.create_publisher(SportModeState, STATE, 10)
scan = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
end, near, tick = time.time() + 60, 0, 0
while time.time() < end and near < 60:
    rclpy.spin_once(node, timeout_sec=0.0)
    if time.time() > until:
        v = (0.0, 0.0, 0.0)
    dt = 0.02
    yaw += v[2] * dt
    x += (v[0] * math.cos(yaw) - v[1] * math.sin(yaw)) * dt
    y += (v[0] * math.sin(yaw) + v[1] * math.cos(yaw)) * dt
    m = SportModeState()
    now = node.get_clock().now().to_msg()
    m.stamp.sec, m.stamp.nanosec = now.sec, now.nanosec
    m.position = [x, y, 0.32]
    m.body_height = 0.32
    m.imu_state.quaternion = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    m.velocity = [float(v[0]), float(v[1]), 0.0]
    state.publish(m)
    if tick % 5 == 0:
        s = LaserScan()
        s.header.stamp, s.header.frame_id = now, "laser"
        s.angle_min, s.angle_increment = -math.pi, math.tau / 360
        s.range_min, s.range_max = 0.1, 12.0
        s.ranges = [math.inf] * 360
        scan.publish(s)
    near = near + 1 if math.hypot(x - GOAL[0], y - GOAL[1]) < 0.25 and not any(v) else 0
    tick += 1
    time.sleep(dt)
off = math.hypot(x - GOAL[0], y - GOAL[1])
print(f"{MODEL}: {off * 100:.0f} cm off, requests used: {sorted(seen)}")
sys.exit(near < 60)
