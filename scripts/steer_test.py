#!/usr/bin/env python3
"""Steering test through the running bobik_driver: left 90, straight, right 90, straight.

Wheels must be off the ground. The drive motors turn slowly too, because the firmware
only steers towards a new angle when a velocity is commanded. Zero is sent at the
end (also on Ctrl+C). Packet format as in motor_test.py.

Usage: steer_test.py [speed_m_s=0.1] [seconds_per_step=3] [host=192.168.1.21]
"""
import socket
import struct
import sys
import time

v = float(sys.argv[1]) if len(sys.argv) > 1 else 0.1
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
host = sys.argv[3] if len(sys.argv) > 3 else "192.168.1.21"
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def send(vx, vy):
    payload = struct.pack("<hhh", int(vx * 5000), int(-vy * 5000), 0)
    s.sendto(b"\x07cmd_vel" + payload, (host, 7654))


try:
    for name, vx, vy in (("LEFT", 0, v), ("STRAIGHT", v, 0), ("RIGHT", 0, -v), ("STRAIGHT", v, 0)):
        print(name, flush=True)
        end = time.time() + secs
        while time.time() < end:
            send(vx, vy)
            time.sleep(0.05)
finally:
    for _ in range(5):
        send(0, 0)
        time.sleep(0.05)
    print("stopped (zero sent)")
