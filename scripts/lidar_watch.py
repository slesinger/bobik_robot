#!/usr/bin/env python3
"""Listen to lidar_ranges from the running bobik_driver (UDP :7655 on the workstation). Read-only.

Payload LaserScan_t: int32 sec, uint32 nanosec, uint32 time_increment, uint16 data[360] (mm,
index = XV-11 angle in degrees; 0 = invalid). Prints the closest valid reading per 30 deg sector.

Usage: lidar_watch.py [seconds=10] [min_mm=60]
"""
import socket
import struct
import sys
import time

GROUP = b"lidar_ranges"
FMT = "<iII360H"
SIZE = struct.calcsize(FMT)


def open_socket():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", 7655))
    s.settimeout(0.5)
    return s


def read_scan(s):
    """Return the 360 ranges in mm of the next lidar datagram, or None on timeout."""
    end = time.time() + 0.5
    while time.time() < end:
        try:
            d, _ = s.recvfrom(4096)
        except socket.timeout:
            return None
        gl = d[0]
        if d[1:1 + gl] == GROUP and len(d) >= 1 + gl + SIZE:
            return struct.unpack_from(FMT, d, 1 + gl)[3:]
    return None


if __name__ == "__main__":
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    lo = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    s = open_socket()
    t0 = time.time()
    print("sector start deg: " + " ".join(f"{a:>5d}" for a in range(0, 360, 30)) + "   valid")
    while time.time() - t0 < secs:
        r = read_scan(s)
        if r is None:
            print("no scan")
            continue
        mins = []
        for a in range(0, 360, 30):
            v = [x for x in r[a:a + 30] if x >= lo]
            mins.append(min(v) if v else 0)
        valid = sum(1 for x in r if x >= lo)
        print(f"{time.time() - t0:6.1f} min mm:   " + " ".join(f"{m:5d}" for m in mins) + f"   {valid:3d}", flush=True)
