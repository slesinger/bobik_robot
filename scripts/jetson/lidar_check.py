#!/usr/bin/env python
"""Count valid XV-11 packets on /dev/ttyUSB0 (Jetson, bobik_driver STOPPED, lidar spinning).

The port is opened first and the rate set while it stays open: with the CH340 on the
3.10 kernel a rate set before re-opening does not take effect. Healthy: about
9200 bytes/s and 420 valid packets/s.
"""
import os, select, subprocess, termios, time

PORT, SECONDS = "/dev/ttyUSB0", 3


def checksum_ok(p):
    c = 0
    for i in range(10):
        c = (c << 1) + (p[2 * i] | p[2 * i + 1] << 8)
    return ((c & 0x7fff) + (c >> 15)) & 0x7fff == (p[20] | p[21] << 8)


fd = os.open(PORT, os.O_RDONLY | os.O_NOCTTY)  # open first, then set the rate
subprocess.check_call("stty -F %s 115200 raw -echo clocal -ixon -ixoff -crtscts cs8 -parenb -cstopb" % PORT, shell=True)
time.sleep(0.3)
termios.tcflush(fd, termios.TCIFLUSH)
buf, end = bytearray(), time.time() + SECONDS
while time.time() < end:
    if select.select([fd], [], [], 0.1)[0]:
        buf += os.read(fd, 4096)
good = sum(1 for i in range(len(buf) - 21)
           if buf[i] == 0xfa and 0xa0 <= buf[i + 1] <= 0xf9 and checksum_ok(buf[i:i + 22]))
print("%d bytes/s, %d valid packets/s" % (len(buf) // SECONDS, good // SECONDS))
