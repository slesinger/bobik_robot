#!/usr/bin/env python3
"""Straight drive through the running bobik_driver with a lidar guard (no ROS).

Sends cmd_vel at 20 Hz in direction dir_deg (0 forward, 90 left, -90 right) until the
odometry distance (mean |ticks| of the three wheels * COEF / TPM) reaches dist_m, then zero.
Stops early (sends zeros) when at least 2 lidar points
  - are closer than CASTER + SIDE_MARGIN to the footprint (any side, all the time), or
  - would come that close if the robot moved on by up to stop_m in the drive direction,
  - no lidar scan for > SCAN_TIMEOUT s (lidar off or WiFi gap),
  - time cap (2 * dist / speed + 5 s), or Ctrl+C.
If this script dies, the firmware stops by itself after 2 missed commands (125 ms).

Lidar (verified 2026-12-06): index = angle in degrees, 0 = robot forward, counter-clockwise
(90 = left); ranges from the rotation axis at base_link (0.12, 0.13) m.
Writes a CSV of caster_raw frames (t, fl_ang, fl_ticks, fr_ang, fr_ticks, r_ang, r_ticks).

Usage: drive_guard.py dist_m dir_deg [speed=0.1] [stop_m=0.25] [csv] [host=192.168.1.21]
"""
import math
import socket
import struct
import sys
import time

dist = float(sys.argv[1])
direction = math.radians(float(sys.argv[2]))
speed = float(sys.argv[3]) if len(sys.argv) > 3 else 0.1
stop_m = float(sys.argv[4]) if len(sys.argv) > 4 else 0.25
csv = open(sys.argv[5], "w") if len(sys.argv) > 5 else None
host = sys.argv[6] if len(sys.argv) > 6 else "192.168.1.21"

TPM, COEF = 621.2, 1.03
LIDAR_X, LIDAR_Y = 0.12, 0.13
# Footprint: equilateral triangle, side 0.60 m, front side at x = +0.20, rear vertex at x = -0.32
# (Honza 2026-12-07; base_link.dae x -0.320..+0.199). Points inside it are the robot itself.
FOOT = [(0.20, 0.30), (-0.32, 0.0), (0.20, -0.30)]
CASTER = 0.03           # m, swivelling casters stick out at the vertices
SIDE_MARGIN = 0.05      # m, Honza: 5 cm is enough (90 cm door)
CLEAR = CASTER + SIDE_MARGIN
SCAN_TIMEOUT = 0.8
LIDAR_FMT = "<iII360H"
LIDAR_SIZE = struct.calcsize(LIDAR_FMT)

dx, dy = math.cos(direction), math.sin(direction)
out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
inp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
inp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
inp.bind(("0.0.0.0", 7655))
inp.setblocking(False)


def send(vx, vy):
    g = b"cmd_vel"
    out.sendto(bytes([len(g)]) + g + struct.pack("<hhh", int(vx * 5000), int(-vy * 5000), 0), (host, 7654))


def inside(px, py):
    sign = None
    for (ax, ay), (bx, by) in zip(FOOT, FOOT[1:] + FOOT[:1]):
        c = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
        if sign is None:
            sign = c > 0
        elif (c > 0) != sign:
            return False
    return True


def foot_dist(px, py):
    """Distance from a point outside the footprint to its edges."""
    best = 9.9
    for (ax, ay), (bx, by) in zip(FOOT, FOOT[1:] + FOOT[:1]):
        ex, ey = bx - ax, by - ay
        t = max(0.0, min(1.0, ((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey)))
        best = min(best, math.hypot(px - ax - t * ex, py - ay - t * ey))
    return best


STEPS = [i * 0.02 for i in range(int(stop_m / 0.02) + 1)]


def danger(ranges):
    """Return (count, description of the closest hit) of lidar points that are, or will be within
    stop_m of travel, closer than CLEAR to the footprint."""
    n, worst, best_t = 0, "", 9.9
    for a, mm in enumerate(ranges):
        if mm < 60:
            continue
        r = mm / 1000.0
        px = LIDAR_X + r * math.cos(math.radians(a))
        py = LIDAR_Y + r * math.sin(math.radians(a))
        if inside(px, py):
            continue  # the robot itself
        for t in STEPS:  # the point relative to the robot after t metres of travel
            if foot_dist(px - t * dx, py - t * dy) < CLEAR:
                n += 1
                if t < best_t:
                    best_t = t
                    worst = f"at {a} deg, {foot_dist(px, py) * 100:.0f} cm from the footprint, hit in {t * 100:.0f} cm"
                break
    return n, worst


if csv:
    csv.write("t,fl_ang,fl_ticks,fr_ang,fr_ticks,r_ang,r_ticks\n")
sums = [0, 0, 0]
t0 = time.time()
last_scan = None
cap = 2 * dist / speed + 5
reason = "distance reached"
print(f"drive {dist} m at {math.degrees(direction):.0f} deg, {speed} m/s, stop margin {stop_m} m -> {host}")
try:
    # wait for the first scan before moving
    while last_scan is None and time.time() - t0 < 3:
        try:
            d, _ = inp.recvfrom(4096)
            gl = d[0]
            if d[1:1 + gl] == b"lidar_ranges" and len(d) >= 1 + gl + LIDAR_SIZE:
                n, c = danger(struct.unpack_from(LIDAR_FMT, d, 1 + gl)[3:])
                if n >= 2:
                    raise SystemExit(f"obstacle before start ({n} points, {c}), not moving")
                last_scan = time.time()
        except BlockingIOError:
            time.sleep(0.01)
    if last_scan is None:
        raise SystemExit("no lidar scan (is the Arduino in ops mode?), not moving")
    next_cmd = time.time()
    while True:
        now = time.time()
        if now >= next_cmd:
            send(speed * dx, speed * dy)
            next_cmd += 0.05
        try:
            d, _ = inp.recvfrom(4096)
        except BlockingIOError:
            d = None
        if d:
            gl = d[0]
            grp = d[1:1 + gl]
            if grp == b"lidar_ranges" and len(d) >= 1 + gl + LIDAR_SIZE:
                last_scan = now
                n, c = danger(struct.unpack_from(LIDAR_FMT, d, 1 + gl)[3:])
                if n >= 2:
                    reason = f"OBSTACLE ({n} points, closest {c})"
                    break
            elif grp == b"caster_raw" and len(d) >= 1 + gl + 12:
                v = struct.unpack_from("<6h", d, 1 + gl)
                sums = [sums[0] + v[1], sums[1] + v[3], sums[2] + v[5]]
                if csv:
                    csv.write(f"{now - t0:.3f}," + ",".join(map(str, v)) + "\n")
        odo = sum(abs(x) for x in sums) / 3 * COEF / TPM
        if odo >= dist:
            break
        if now - last_scan > SCAN_TIMEOUT:
            reason = "LIDAR TIMEOUT"
            break
        if now - t0 > cap:
            reason = "time cap"
            break
        if not d:
            time.sleep(0.005)
except KeyboardInterrupt:
    reason = "Ctrl+C"
finally:
    for _ in range(3):
        send(0, 0)
        time.sleep(0.05)
# collect the ticks of the coast-down
end = time.time() + 1.5
while time.time() < end:
    try:
        d, _ = inp.recvfrom(4096)
    except BlockingIOError:
        time.sleep(0.01)
        continue
    gl = d[0]
    if d[1:1 + gl] == b"caster_raw" and len(d) >= 1 + gl + 12:
        v = struct.unpack_from("<6h", d, 1 + gl)
        sums = [sums[0] + v[1], sums[1] + v[3], sums[2] + v[5]]
        if csv:
            csv.write(f"{time.time() - t0:.3f}," + ",".join(map(str, v)) + "\n")
odo = [abs(x) * COEF / TPM for x in sums]
print(f"stop: {reason} after {time.time() - t0:.1f} s")
print(f"ticks FL {sums[0]} FR {sums[1]} R {sums[2]}; odometry (x{COEF}) "
      f"FL {odo[0]*100:.1f} FR {odo[1]*100:.1f} R {odo[2]*100:.1f} cm")
