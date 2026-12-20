#!/usr/bin/env python3
"""Connects any robot to Robo-Sim. Start here when nothing else fits.

Robo-Sim connects to this program over TCP. Both sides send JSON, one message
per line. In the robot's file, write: connection = "json"

To Robo-Sim, about 20 times per second or more:
  {"odom": {"position": [x, y, z], "yaw": a, "velocity": [vx, vy, vz]}}
      Metres and radians. x and y on the floor, z up. Instead of "yaw" you can
      send "orientation": [x, y, z, w].
  {"scan": {"angle_min": a, "angle_increment": b, "range_min": c,
            "range_max": d, "ranges": [1.2, null, ...]}}
      One turn of a laser scanner. null: nothing was hit.
  {"joints": {"names": ["joint1", ...], "positions": [0.1, ...]}}
      For arms, with the names from the URDF file.
  {"bumper": true}
      Whether the bumper is pressed, for robots with "bumper = true".
  {"imu": {"turn": [wx, wy, wz], "accel": [ax, ay, az]}}
      An IMU's reading in the robot's frame, for robots with "imu" in their
      file: rad/s, and m/s² with gravity. With every odometry message or more
      often. The brain then takes the robot's turns from it.
  {"located": {"position": [x, y, z], "yaw": a}}
      Where the robot's own navigation says it is on its map, if it has one.
      Better than odometry, which drifts.
  {"status": "Battery low"}
      Shown to the user. "" clears it.

From Robo-Sim:
  {"velocity": {"x": 0.5, "y": 0.0, "z": 0.0, "turn": 0.1}}
      20 times per second, in the robot's own frame: x forward, y left, z up.
  {"trajectory": {"joints": [...], "points": [{"time": 0.05, "positions": [...]}]}}
      Replaces the one that is running. A single point means: stop.
  {"gripper": {"close": true}}
      Closes an arm's gripper; false opens it.
  {"land": true}

IMPORTANT: the robot must stop by itself when no velocity came for half a
second, or when the connection is lost. This example shows how.

This example moves an imaginary robot. Replace the class `Robot`.
"""
import json
import math
import select
import signal
import socket
import sys
import time


class Robot:
    """Replace these methods with calls to your robot."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.v = (0.0, 0.0, 0.0)

    def connected(self):
        """Robo-Sim has just connected."""

    def drive(self, x, y, turn):
        self.v = (x, y, turn)

    def update(self, dt):
        x, y, turn = self.v
        self.yaw += turn * dt
        self.x += (x * math.cos(self.yaw) - y * math.sin(self.yaw)) * dt
        self.y += (x * math.sin(self.yaw) + y * math.cos(self.yaw)) * dt

    def position(self):
        return {"position": [self.x, self.y, 0.0], "yaw": self.yaw, "velocity": [*self.v[:2], 0.0]}

    def status(self):
        """Anything the user should know, such as an emergency stop."""
        return ""

    def bumper(self):
        """True while the bumper is pressed. None: the robot has none."""
        return None

    def imu(self):
        """The IMU's turn rates and accelerations. None: the robot has none."""
        return None

    def grip(self, close):
        """Closes the gripper, or opens it."""


def serve(connection, robot):
    connection.setblocking(False)
    received = b""
    last_command = last_time = time.monotonic()
    while True:
        select.select([connection], [], [], 0.02)
        try:
            data = connection.recv(65536)
            if not data:
                return
            received += data
        except BlockingIOError:
            pass
        *lines, received = received.split(b"\n")
        for line in lines:
            message = json.loads(line)
            if "velocity" in message:
                v = message["velocity"]
                robot.drive(v["x"], v["y"], v["turn"])
                last_command = time.monotonic()
            if "gripper" in message and hasattr(robot, "grip"):
                robot.grip(bool(message["gripper"]["close"]))
        now = time.monotonic()
        if now - last_command > 0.5:
            robot.drive(0.0, 0.0, 0.0)
        robot.update(now - last_time)
        last_time = now
        message = {"odom": robot.position(), "status": robot.status()}
        bumper = robot.bumper() if hasattr(robot, "bumper") else None
        if bumper is not None:
            message["bumper"] = bool(bumper)
        imu = robot.imu() if hasattr(robot, "imu") else None
        if imu is not None:
            message["imu"] = imu
        connection.sendall(json.dumps(message).encode() + b"\n")


def run(robot, port=9000):
    # Also stop the robot when this program is told to end.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    server = socket.create_server(("0.0.0.0", port))
    print(f"Waiting for Robo-Sim on port {port}", flush=True)
    while True:
        connection, address = server.accept()
        print(f"Connected to {address[0]}", flush=True)
        with connection:
            try:
                robot.connected()
                try:
                    serve(connection, robot)
                finally:
                    robot.drive(0.0, 0.0, 0.0)
            except OSError as error:
                print(error, flush=True)


if __name__ == "__main__":
    run(Robot(), *map(int, sys.argv[1:]))
