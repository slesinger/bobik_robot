#!/usr/bin/env python3
"""Simulation of the wheel speed regulator (bobik_arduino, Caster::driveControl, 2026-12-05).

Wheel curves are measured with the wheels in the air. There is no robot mass / floor
inertia in the model, so it does not show the speed wave seen on the floor.
The gains here are copied by hand from robot_defines.h and robot_config.h.
"""
# Control law of Caster::driveControl against the measured (unloaded) wheel curves incl. static friction.
curves={ # running (pwm, ticks/frame), break-loose pwm, ff0, k, start_pwm
 'FL':([(30,0),(90,10.4),(108,13.2),(144,14.9),(181,14.6),(255,15)],85,25,6.3,95),
 'FR':([(25,0),(53,4.8),(71,8.1),(90,9.8),(108,11.4),(144,12.4),(181,13.5),(255,14)],50,21,7.1,70),
 'R': ([(28,0),(71,9.6),(90,11.7),(108,13.3),(144,14.7),(181,15.4),(255,16)],65,20,5.8,80)}
def interp(c,p):
    if p<=c[0][0]: return 0
    for (a,x),(b,y) in zip(c,c[1:]):
        if p<=b: return x+(y-x)*(p-a)/(b-a)
    return c[-1][1]
KMIN=2
def run(name,v,load=0,tau=0.1,frames=400):
    c,brk,p0,k,start=curves[name]
    sp=v*621.2/20; D=bias=filt=prev=0; w=0; pos=0; sf=0; se=0; scale=0; moved=0; want=0; first=None; fault=False; hist=[]
    for i in range(frames):
        meas=int(pos); pos-=meas
        scale=min(1,scale+0.2); s=sp*scale
        if prev>0:
            D=max(-18.6,min(18.6,D+prev-meas)); filt=.5*filt+.5*meas
            if meas==0 and D>0: sf+=1; se+=prev
            elif meas>0: sf=0; se=0
        else: filt=s
        if sf>=10 and se>=5: fault=True; break
        bias=max(-100,min(100,bias+.15*D)); ff=p0+k*s
        pwm=ff+bias+3*D+2*(s-filt)
        if filt>1.25*s+1 and pwm>ff: pwm=ff
        if sf>=2 and D>=KMIN: pwm=max(pwm,start+5*(sf-2))
        pwm=max(0,min(255,int(pwm+.5)))
        target=interp(c,pwm-load) if (w>0.05 or pwm-load>=brk) else 0
        w+=(target-w)*min(1,.05/tau); pos+=w; moved+=w; want+=s; prev=s
        if first is None and moved>=1: first=(i+1)*0.05
        hist.append(w)
    if fault: return "STALL FAULT"
    t=hist[40:]; m=sum(t)/len(t)
    return f"mean {m/sp:4.2f}x  ripple {min(t)/sp:4.2f}..{max(t)/sp:4.2f}  lag {(want-moved)/621.2*1000:5.1f} mm  first tick {first:.2f} s"
for load in (0,30):
    print(f"== extra load {load} PWM")
    for v in (0.03,0.05,0.1,0.2,0.3):
        for n in curves: print(f"{v:.2f} {n}: {run(n,v,load)}")
