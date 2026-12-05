#!/usr/bin/env python
"""Read caster states straight from the Arduino and optionally drive forward.

Runs on the Jetson with bobik_driver STOPPED (it owns the port otherwise).
Usage: tick_test.py [speed_m_s=0 (read only)] [seconds=4] [command_period_s=0.025] [nozero] [trace]
With "nozero" the stream is just cut off and the stop is watched; zero is sent only afterwards.
The firmware stops by itself when commands stop; zero is still sent at the end of a drive.
Fault messages (type 6) seen during the run are printed.
With "trace" every received frame of the drive is printed: arrival time and ticks of FL FR R.
"""
from __future__ import print_function
import os, select, signal, struct, sys, time

speed = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
period = float(sys.argv[3]) if len(sys.argv) > 3 else 0.025  # command period [s], keep below the 50 ms firmware frame
PORT = "/dev/ttyTHS1"
os.system("stty -F %s 19200 raw -echo cs8 -cstopb -parenb -crtscts clocal" % PORT)
fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY)


def stop_signal(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGHUP, stop_signal)
signal.signal(signal.SIGTERM, stop_signal)


def cmd(v):
    os.write(fd, b"\xfb\x01" + struct.pack("<hhh", int(v * 5000), 0, 0))


nozero = "nozero" in sys.argv[4:]
trace = "trace" in sys.argv[4:]


COEF = (1.022, 1.068, 0.996)  # drive_coef FL, FR, R in robot_config.h
faults = set()  # (code, wheel mask, seq)
raw = [b""]


def scan_faults(data):
    raw[0] += data
    i = raw[0].find(b"\xee\x06\x01")
    while i >= 0 and len(raw[0]) >= i + 6:
        if raw[0][i + 5:i + 6] == b"\x00":
            faults.add(struct.unpack("<3B", raw[0][i + 2:i + 5]))
        raw[0] = raw[0][i + 3:]
        i = raw[0].find(b"\xee\x06\x01")
    raw[0] = raw[0][-5:]


def run(duration, v, send):
    """Return list of (time, 6 values) frames received during the period."""
    buf, frames, start, last = b"", [], time.time(), 0
    while time.time() - start < duration:
        if send and time.time() - last >= period:
            cmd(v)
            last = time.time()
        if select.select([fd], [], [], 0.01)[0]:
            data = os.read(fd, 512)
            scan_faults(data)
            buf += data
        while True:
            i = buf.find(b"\xee\x02")
            if i < 0 or len(buf) < i + 15:
                break
            if buf[i + 14:i + 15] == b"\xee":  # next message starts where expected
                frames.append((time.time() - start, struct.unpack("<6h", buf[i + 2:i + 14])))
            buf = buf[i + 2:]
    return frames


def report(title, frames):
    print("== %s: %d frames" % (title, len(frames)))
    if not frames:
        return
    for n, name in enumerate(("FL", "FR", "R ")):
        rot = [f[1][2 * n] for f in frames]
        ticks = [f[1][2 * n + 1] for f in frames]
        steady = [f[1][2 * n + 1] for f in frames if f[0] > 1.0]
        span = frames[-1][0] - frames[0][0]
        print("%s ticks total %6d  per frame after 1 s %6.2f  angle %6.1f..%6.1f deg  (%.1f ticks/s)" % (
            name, sum(ticks), float(sum(steady)) / len(steady) if steady else 0,
            min(rot) * 180.0 / 8192, max(rot) * 180.0 / 8192,
            sum(ticks) / span if span else 0))
        if steady:
            first = next((t for t, f in frames if f[2 * n + 1]), None)
            print("   after 1 s per frame min %d max %d, first tick at %s s" % (
                min(steady), max(steady), "%.2f" % first if first is not None else "-"))


if speed == 0:
    report("read only", run(secs, 0, False))
else:
    try:
        drive = run(secs, speed, True)
        report("drive %.2f m/s" % speed, drive)
        if trace:
            for t, f in drive:
                print("T %6.3f %3d %3d %3d" % (t, f[1], f[3], f[5]))
        print("expected ticks per frame FL %.2f FR %.2f R %.2f" % tuple(speed / 20 * 240 / (0.123 * 3.14159265) / c for c in COEF))
        for code, mask, seq in sorted(faults):
            print("FAULT code %d wheel mask %d seq %d" % (code, mask, seq))
        if nozero:
            after = run(1.5, 0, False)
            moving = [t for t, f in after if f[1] or f[3] or f[5]]
            print("stream cut, no zero: last tick seen %.2f s later" % (max(moving) if moving else 0))
    finally:
        for _ in range(5):
            cmd(0)
            time.sleep(0.05)
        print("stopped (zero sent)")
    report("after stop", run(1.5, 0, False))
