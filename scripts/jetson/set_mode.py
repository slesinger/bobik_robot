#!/usr/bin/env python
"""Switch Bobik between operations and development mode. Runs on the Jetson.

Usage: set_mode.py ops|dev
  ops  lidar spins (default)
  dev  lidar stopped, for quiet work on the bench
The mode is stored in the Arduino EEPROM and survives power cycles.
bobik_driver owns the serial port, so it is stopped and started again around the command.
"""
from __future__ import print_function
import os, subprocess, sys, termios, time

MODES = {"ops": b"\x00", "dev": b"\x01"}
PORT = "/dev/ttyTHS1"

if len(sys.argv) != 2 or sys.argv[1] not in MODES:
    sys.exit(__doc__)

was_running = b"start/running" in subprocess.check_output(["sudo", "status", "bobik"])
if was_running:
    subprocess.check_call(["sudo", "stop", "bobik"])
try:
    subprocess.check_call(["stty", "-F", PORT, "19200", "raw", "-echo", "cs8", "-cstopb", "-parenb", "-crtscts", "clocal"])
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY)
    for _ in range(3):
        os.write(fd, b"\xfa\x02" + MODES[sys.argv[1]] + b"\x00")
        termios.tcdrain(fd)
        time.sleep(0.1)
    os.close(fd)
    print("mode %s sent" % sys.argv[1])
finally:
    if was_running:
        subprocess.check_call(["sudo", "start", "bobik"])
