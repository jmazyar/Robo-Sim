"""Runs the sketch, compiled for the PC, behind a serial port.

  python3 arduino.py PROGRAM LINK       creates LINK, the serial port
"""
import os
import pty
import subprocess
import sys
import tty

master, slave = pty.openpty()
tty.setraw(slave)
os.symlink(os.ttyname(slave), sys.argv[2])
sys.exit(subprocess.run([sys.argv[1]], stdin=master, stdout=master).returncode)
