#!/usr/bin/env python3
"""Command arrival gaps at bobik_driver, from its upstart log (run on the Jetson).

Reads "ZMQ Received" lines from /var/log/upstart/bobik.log (stdin) and prints
gap statistics for the last burst of commands (bursts split at > 1 s silence).
Usage: sudo grep -a "ZMQ Received" /var/log/upstart/bobik.log | tail -2000 | python3 cmd_gaps.py
"""
import re
import sys

ts = []
for line in sys.stdin:
    m = re.search(r"(\d\d):(\d\d):(\d\d\.\d+)", line)
    if m:
        ts.append(int(m[1]) * 3600 + int(m[2]) * 60 + float(m[3]))
bursts = [[ts[0]]]
for a, b in zip(ts, ts[1:]):
    (bursts.append([b]) if b - a > 1 else bursts[-1].append(b))
bs = bursts[-1]
g = sorted(b - a for a, b in zip(bs, bs[1:]))
print("n=%d dur=%.1fs median=%.3f p99=%.3f max=%.3f gaps>100ms=%d gaps>125ms=%d" % (
    len(bs), bs[-1] - bs[0], g[len(g) // 2], g[int(len(g) * 0.99)], g[-1],
    sum(x > 0.1 for x in g), sum(x > 0.125 for x in g)))
