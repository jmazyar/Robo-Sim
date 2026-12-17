"""A Roomba at the other end of a serial cable, as iRobot's document describes it.

  python3 roomba.py LINK       creates LINK, the serial port
"""
import math
import os
import pty
import struct
import sys
import time
import tty

master, slave = pty.openpty()
tty.setraw(slave)
os.symlink(os.ttyname(slave), sys.argv[1])
os.set_blocking(master, False)

LENGTH = {128: 1, 131: 1, 145: 5, 149: 6}
COUNTS_PER_MM = 508.8 / (math.pi * 72.0)
mode, speeds = 0, [0, 0]  # left, right, in mm/s
counts = [65000.0, 65500.0]  # they are about to start again at 0
received, last = b"", time.monotonic()
while True:
    time.sleep(0.005)
    now = time.monotonic()
    counts = [(c + v * COUNTS_PER_MM * (now - last)) % 65536 for c, v in zip(counts, speeds)]
    last = now
    try:
        received += os.read(master, 4096)
    except BlockingIOError:
        pass
    while received and len(received) >= LENGTH[received[0]]:
        command, received = received[: LENGTH[received[0]]], received[LENGTH[received[0]] :]
        if command[0] == 128:
            mode = 1
        elif command[0] == 131:
            assert mode > 0, "Safe without Start"
            mode = 2
        elif command[0] == 145 and mode == 2:
            right, left = struct.unpack(">hh", command[1:])
            assert abs(left) <= 500 and abs(right) <= 500
            speeds = [left, right]
            print("speeds", left, right, flush=True)
        elif command[0] == 149:
            assert command == bytes([149, 4, 7, 35, 43, 44])
            os.write(master, struct.pack(">BBHH", 0, mode, int(counts[0]), int(counts[1])))
