#!/usr/bin/env python3
"""Wheel speed regulator simulation v2 (bobik_arduino Caster::driveControl + Bobik::execute).

Differences from regulator_sim.py:
- all three wheels run together with the common drive_scale (start ramp, struggle slowdown),
  as in Bobik::execute;
- motor model with separate time constants: driven (PWM on), coasting (PWM below the running
  threshold but > 0: the H-bridge only coasts, the firmware never reverses) and braking
  (pwm == 0: IN1 = IN2 = LOW with EN high);
- integer ticks with a fractional carry, like the IR counter.
Wheel curves are the unloaded sweep (2026-12-05). Time constants are FITTED to the in-air trace
of 2026-12-05 (driver-air-0.1-1230.csv), not measured.

Usage: regulator_sim2.py [variant=old|new] [v_m_s=0.1] [frames=80] [load_pwm=0] [trace]
"""
import sys

TPM = 621.2  # ticks per metre
CURVES = {  # running (pwm, ticks/frame), break-loose pwm, ff0, k, start_pwm
    'FL': ([(30, 0), (90, 10.4), (108, 13.2), (144, 14.9), (181, 14.6), (255, 15)], 85, 25, 6.3, 95),
    'FR': ([(25, 0), (53, 4.8), (71, 8.1), (90, 9.8), (108, 11.4), (144, 12.4), (181, 13.5), (255, 14)], 50, 21, 7.1, 70),
    'R': ([(28, 0), (71, 9.6), (90, 11.7), (108, 13.3), (144, 14.7), (181, 15.4), (255, 16)], 65, 20, 5.8, 80)}

P = dict(DEBT_MAX_M=0.03, KP=2.0, KI=3.0, KB=0.15, BIAS_MAX=100.0, OVERSPEED=1.25, KICK_FRAMES=2,
         KICK_MIN=5.0, KICK_STEP=5, STALL_FRAMES=10, STALL_MIN=5.0, START_STEP=0.2, SLOWDOWN=0.95,
         SPEEDUP=0.02, SCALE_MIN=0.3)
# fitted motor time constants [s]
TAU_UP, TAU_COAST, TAU_BRAKE = 0.06, 0.30, 0.05


def interp(c, p):
    if p <= c[0][0]:
        return 0.0
    for (a, x), (b, y) in zip(c, c[1:]):
        if p <= b:
            return x + (y - x) * (p - a) / (b - a)
    return c[-1][1]


class Wheel:
    def __init__(self, name, variant, load):
        self.c, self.brk, self.ff0, self.k, self.start = CURVES[name]
        self.variant, self.load = variant, load
        self.debt = self.bias = self.speed = self.prev = 0.0
        self.sf = 0; self.se = 0.0; self.struggle = 0; self.pwm = 0
        self.w = 0.0; self.pos = 0.0; self.meas = 0
        self.total = 0

    def control(self, setpoint):
        dm = P['DEBT_MAX_M'] * TPM
        m = self.meas
        if setpoint <= 0:
            self.prev = self.debt = self.bias = self.speed = 0; self.sf = 0; self.se = 0; self.struggle = 0
            self.pwm = 0
            return
        if self.prev > 0:
            lo = -dm
            self.debt = max(lo, min(dm, self.debt + self.prev - m))
            self.speed = 0.5 * self.speed + 0.5 * m
            if m == 0 and self.debt > 0:
                self.sf += 1; self.se += self.prev
            elif m > 0:
                self.sf = 0; self.se = 0
        else:
            self.speed = setpoint
        ff = self.ff0 + self.k * setpoint
        if self.variant == 'old':
            if not (NEW.get('FREEZE', 0) and self.sf > 0):  # FREEZE=1: no bias wind-up while the wheel is stuck
                self.bias = max(-P['BIAS_MAX'], min(P['BIAS_MAX'], self.bias + P['KB'] * self.debt))
            pwm = ff + self.bias + P['KI'] * self.debt + P['KP'] * (setpoint - self.speed)
            if self.speed > P['OVERSPEED'] * setpoint + 1.0 and pwm > ff:
                pwm = ff
        else:
            # B: same gains, symmetric debt; bias frozen while the wheel is stuck (no wind-up before
            # it breaks loose); overspeed cap at ff + bias; PWM floor ff0 + bias while driving, so a
            # wheel that is ahead coasts slowly instead of braking to a stop (restart needs a kick)
            if self.sf == 0:
                self.bias = max(-P['BIAS_MAX'], min(P['BIAS_MAX'], self.bias + P['KB'] * self.debt))
            base = ff + self.bias
            pwm = base + P['KI'] * self.debt + P['KP'] * (setpoint - self.speed)
            if self.speed > P['OVERSPEED'] * setpoint + 1.0 and pwm > base:
                pwm = base
            if self.debt > -NEW['FLOOR_AHEAD'] * dm:  # far ahead: let it brake as before
                pwm = max(pwm, self.ff0 + max(self.bias, 0.0) + NEW['FLOOR_FRAC'] * self.k * setpoint)
        if self.sf >= P['KICK_FRAMES'] and self.debt >= P['KICK_MIN']:
            pwm = max(pwm, self.start + P['KICK_STEP'] * (self.sf - P['KICK_FRAMES']))
        self.pwm = max(0, min(255, int(pwm + 0.5)))
        behind = (self.pwm == 255 and self.debt > dm / 2) or self.debt >= dm - 1
        self.struggle = min(self.struggle + 1, 200) if behind else 0
        self.prev = setpoint

    def physics(self):
        eff = self.pwm - self.load
        moving = self.w > 0.05
        target = interp(self.c, eff) if (moving or eff >= self.brk) else 0.0
        if self.pwm == 0:
            tau = TAU_BRAKE; target = 0.0
        elif target >= self.w:
            tau = TAU_UP
        else:
            tau = TAU_COAST
        self.w += (target - self.w) * min(1.0, 0.05 / tau)
        self.pos += self.w
        self.meas = int(self.pos); self.pos -= self.meas
        self.total += self.meas


NEW = dict(FLOOR_FRAC=0.3, FLOOR_AHEAD=0.5)


def run(variant='old', v=0.1, frames=80, load=0, trace=False):
    ws = [Wheel(n, variant, load) for n in CURVES]
    sp = v * TPM / 20
    scale = 0.0
    out = []; want = 0.0
    for i in range(frames):
        struggling = any(w.struggle >= P['STALL_FRAMES'] // 2 for w in ws)
        if struggling:
            scale = max(scale * P['SLOWDOWN'], P['SCALE_MIN'])
        else:
            scale = min(scale + (P['START_STEP'] if i < 6 else P['SPEEDUP']), 1.0)
        want += sp * scale if i > 0 else 0
        for w in ws:
            w.control(sp * scale)
        for w in ws:
            w.physics()
        out.append([w.meas for w in ws])
        if trace:
            print(f"{i*0.05:5.2f} scale {scale:4.2f}  " + "  ".join(f"{n} {w.pwm:3d} {w.meas:2d}" for n, w in zip(CURVES, ws)))
    return out, sp, [(w.total - want) / TPM * 1000 for w in ws]


def stats(out, sp, skip=20):
    t = out[skip:]
    res = []
    for j in range(3):
        col = [r[j] for r in t]
        mean = sum(col) / len(col)
        zeros = sum(1 for x in col if x == 0)
        sd = (sum((x - mean) ** 2 for x in col) / len(col)) ** 0.5
        res.append(f"mean {mean/sp:4.2f}x sd {sd:4.2f} max {max(col):2d} zeros {zeros:2d}")
    return res


def wave(out, sp, start=0):
    m = [sum(r) / 3 for r in out[start:]]
    w = 10
    return [sum(m[i:i + w]) / w for i in range(0, len(m) - w + 1, 5)]


if __name__ == '__main__':
    a = [x for x in sys.argv[1:] if '=' not in x]
    for kv in [x for x in sys.argv[1:] if '=' in x]:  # overrides, e.g. TAU_UP=0.4 KB=0.05
        k, v = kv.split('=')
        if k in P:
            P[k] = float(v)
        elif k in NEW:
            NEW[k] = float(v)
        else:
            globals()[k] = float(v)
    variant = a[0] if a else 'old'
    v = float(a[1]) if len(a) > 1 else 0.1
    frames = int(a[2]) if len(a) > 2 else 80
    load = float(a[3]) if len(a) > 3 else 0
    out, sp, err = run(variant, v, frames, load, trace='trace' in a)
    print(f"{variant} v={v} load={load}: target {sp:.2f} ticks/frame")
    for n, s, e in zip(CURVES, stats(out, sp), err):
        print(f"  {n}: {s} dist err {e:+5.1f} mm")
    print("  wave:", " ".join(f"{x:.1f}" for x in wave(out, sp)))
