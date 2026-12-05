#!/usr/bin/env python3
"""Print 20 s of the Arduino USB output after opening the port (which resets the Mega).

Run on the workstation with the Mega connected by USB and motor power OFF.
Expect "Enabling DMP...". Do not use /dev/ttyUSB0 here: that is another device.
"""
import os,termios,time,select,tty
fd=os.open('/dev/serial/by-id/usb-1a86_USB2.0-Serial-if00-port0',os.O_RDWR|os.O_NOCTTY)
tty.setraw(fd); a=termios.tcgetattr(fd); a[4]=a[5]=termios.B9600; termios.tcsetattr(fd,termios.TCSANOW,a)
t=time.time(); buf=b''
while time.time()-t<20:
    if select.select([fd],[],[],0.5)[0]:
        d=os.read(fd,500); buf+=d
print(len(buf),'bytes'); print(buf[:1500])
