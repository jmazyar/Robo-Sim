#!/usr/bin/env python3
"""Connects small robots on a USB or serial cable to Robo-Sim.

  python3 serial_robot.py roomba /dev/ttyUSB0
  python3 serial_robot.py arduino /dev/ttyACM0

Run it on the computer that the robot is plugged into, such as a Raspberry Pi
on the robot. In Robo-Sim, enter that computer's address and port 9000.

roomba   Roomba 500, 600, 700 and 800, and Create 2: the models with a round
         7-pin socket. Needs a USB cable made for it.
arduino  A robot with two driven wheels and arduino_robot/arduino_robot.ino.

Windows also needs: pip install pyserial
"""
import argparse
import math
import os
import struct
import time

import adapter


def open_port(path, baud):
    """Returns two functions: read what has arrived, and write."""
    try:
        import termios
        import tty
    except ImportError:
        import serial

        port = serial.Serial(path, baud, timeout=0, write_timeout=0.2)
        return lambda: port.read(4096), port.write
    port = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(port)
    settings = termios.tcgetattr(port)
    settings[4] = settings[5] = getattr(termios, f"B{baud}")
    termios.tcsetattr(port, termios.TCSANOW, settings)

    def read():
        try:
            return os.read(port, 4096)
        except BlockingIOError:
            return b""

    return read, lambda data: os.write(port, data)


class TwoWheels:
    """Works out the position from how far each wheel has turned."""

    def __init__(self, track, max_speed):
        self.track, self.max_speed = track, max_speed
        self.x = self.y = self.yaw = 0.0
        self.speed = 0.0
        self.wheels = (0.0, 0.0)
        self.heard = time.monotonic()
        self.message = ""
        self.bumped = None  # None: no bumper

    def drive(self, x, _y, turn):
        left, right = x - turn * self.track / 2, x + turn * self.track / 2
        # Too fast: both slower, so that the curve stays the same.
        slower = max(1.0, abs(left) / self.max_speed, abs(right) / self.max_speed)
        self.speed = x / slower
        self.wheels = (left / slower, right / slower)
        self.send_wheels(*self.wheels)

    def moved(self, left, right):
        """The wheels rolled this far, in metres."""
        self.heard = time.monotonic()
        turn = (right - left) / self.track
        middle = self.yaw + turn / 2
        self.x += (left + right) / 2 * math.cos(middle)
        self.y += (left + right) / 2 * math.sin(middle)
        self.yaw += turn

    def position(self):
        if time.monotonic() - self.heard > 0.5:
            return None  # Robo-Sim stops when it no longer knows the position.
        return {"position": [self.x, self.y, 0.0], "yaw": self.yaw, "velocity": [self.speed, 0.0, 0.0]}

    def status(self):
        return self.message if self.position() else "The robot does not answer. Is it on?"

    def bumper(self):
        return self.bumped


class Roomba(TwoWheels):
    """iRobot's Open Interface.

    A Roomba keeps its last speed when the cable is pulled out, so fasten it.
    """

    METRES_PER_COUNT = math.pi * 0.072 / 508.8
    # Bumper and wheel drops, mode, and what the left and right encoders count.
    QUESTION = bytes([149, 4, 7, 35, 43, 44])
    ANSWER = struct.Struct(">BBHH")

    def __init__(self, path):
        super().__init__(track=0.235, max_speed=0.5)
        self.read, self.write = open_port(path, 115200)
        self.counts = None
        self.bumped = False
        self.asked = 0.0
        self.received = b""

    def connected(self):
        # Start, then Safe: it stops by itself at stairs and when lifted.
        self.write(bytes([128, 131]))
        self.counts, self.received = None, b""

    def send_wheels(self, left, right):
        if self.bumped and left + right > 0:
            left = right = 0.0
        self.write(struct.pack(">Bhh", 145, round(right * 1000), round(left * 1000)))

    def update(self, _dt):
        self.received += self.read()
        now = time.monotonic()
        if len(self.received) >= self.ANSWER.size:
            bumps, mode, *counts = self.ANSWER.unpack(self.received[: self.ANSWER.size])
            self.received = b""
            self.asked = 0.0
            if bumps < 16 and mode < 4:
                self.answered(bumps, mode, counts)
        if now - self.asked > 0.2:
            self.read()
            self.received = b""
            self.write(self.QUESTION)
            self.asked = now

    def answered(self, bumps, mode, counts):
        # The counters start again at 0 after 65535.
        steps = [(new - old + 32768) % 65536 - 32768 for new, old in zip(counts, self.counts or counts)]
        self.counts = counts
        if max(map(abs, steps)) * self.METRES_PER_COUNT > 0.5:
            return  # It cannot be that fast: the cable was disturbed.
        self.moved(*(s * self.METRES_PER_COUNT for s in steps))
        hit = bool(bumps & 3)
        if hit and not self.bumped:
            self.bumped = True
            self.send_wheels(*self.wheels)
        self.bumped = hit
        if mode < 2:
            self.message = "Roomba stopped itself: lifted, at a stair, or charging. Put it on the floor and connect again."
        elif hit:
            self.message = "The bumper is pressed. It only drives backwards now."
        else:
            self.message = ""


class Arduino(TwoWheels):
    """Sends "d LEFT RIGHT", the speeds in mm/s. Gets back "w LEFT RIGHT", the
    distance that each wheel has rolled since the start, in mm, and "b 1" or
    "b 0" if it has a bumper switch."""

    def __init__(self, path, track, max_speed):
        super().__init__(track, max_speed)
        self.read, self.write = open_port(path, 115200)
        self.rolled = None
        self.received = b""

    def connected(self):
        self.rolled = None

    def send_wheels(self, left, right):
        self.write(b"d %d %d\n" % (round(left * 1000), round(right * 1000)))

    def update(self, _dt):
        self.received += self.read()
        *lines, self.received = self.received.split(b"\n")
        for line in lines:
            if line.startswith(b"b "):
                self.bumped = line[2:3] == b"1"
                continue
            try:
                word, left, right = line.split()
                rolled = (float(left), float(right))
            except ValueError:
                continue  # half a line, from before we listened
            if word == b"w":
                old = self.rolled or rolled
                self.rolled = rolled
                self.moved(*((new - o) / 1000 for new, o in zip(rolled, old)))


def main():
    args = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    args.add_argument("robot", choices=["roomba", "arduino"])
    args.add_argument("serial", help="/dev/ttyUSB0, /dev/ttyACM0, or COM3")
    args.add_argument("--port", type=int, default=9000, help="for Robo-Sim")
    args.add_argument("--track", type=float, default=0.15, help="arduino: metres between the wheels")
    args.add_argument("--max-speed", type=float, default=0.4, help="arduino: the fastest a wheel can go, in m/s")
    args = args.parse_args()
    if args.robot == "roomba":
        robot = Roomba(args.serial)
    else:
        robot = Arduino(args.serial, args.track, args.max_speed)
    adapter.run(robot, args.port)


if __name__ == "__main__":
    main()
