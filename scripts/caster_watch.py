#!/usr/bin/env python3
"""Listen to caster_raw from the running bobik_driver (UDP :7655 on the workstation).

Datagram = 1 byte group length + group + payload. caster_raw payload is
MsgCasterJointStates_t = 6x int16 LE: FL angle, FL ticks, FR angle, FR ticks,
R angle, R ticks (ticks per frame, ~20 Hz). Read-only, sends nothing.

Usage: caster_watch.py [seconds=10] [csv_out]
"""
import socket
import struct
import sys
import time

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
out = open(sys.argv[2], "w") if len(sys.argv) > 2 else None

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(("0.0.0.0", 7655))
s.settimeout(0.5)

if out:
    out.write("t,fl_ang,fl_ticks,fr_ang,fr_ticks,r_ang,r_ticks\n")
t0 = time.time()
n = 0
sums = [0, 0, 0]
while time.time() - t0 < secs:
    try:
        d, _ = s.recvfrom(2048)
    except socket.timeout:
        continue
    gl = d[0]
    if d[1:1 + gl] != b"caster_raw" or len(d) < 1 + gl + 12:
        continue
    v = struct.unpack_from("<6h", d, 1 + gl)
    t = time.time() - t0
    n += 1
    sums = [sums[0] + v[1], sums[1] + v[3], sums[2] + v[5]]
    line = f"{t:6.2f}  FL {v[0]:5d} {v[1]:4d}   FR {v[2]:5d} {v[3]:4d}   R {v[4]:5d} {v[5]:4d}"
    if any(v[1::2]) or n % 20 == 1:
        print(line, flush=True)
    if out:
        out.write(f"{t:.3f}," + ",".join(map(str, v)) + "\n")
print(f"{n} msgs in {secs:.0f} s; tick sums FL {sums[0]} FR {sums[1]} R {sums[2]}")
