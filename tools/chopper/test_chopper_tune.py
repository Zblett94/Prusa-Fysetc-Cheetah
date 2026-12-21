#!/usr/bin/env python3
"""Chopper tuner against a simulated printer and sensor (no hardware):
 - it finds a setting that is better, keeps the current one if nothing is better or if the
   better one is worse at one speed or clicks,
 - the constant speed window is right for any acceleration,
 - the serial side: replies between other lines, errors, the setting restored after an error."""
import math, os, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chopper_tune as ct

fails = 0
def check(name, ok):
    global fails
    print(('ok   ' if ok else 'FAIL ') + name)
    fails += not ok


class SimRig:
    """vibration = f(setting, speed); accel, latency and orientation unknown to the tuner"""
    def __init__(self, model, seed, accel=1250.0, col=1, clicks=lambda c: 0):
        self.model, self.rng, self.accel, self.col, self.clicks = model, np.random.default_rng(seed), accel, col, clicks
        self.fs, self.pos, self.set = 1583.0, 0.0, []
    def prepare(self): pass
    def set_chopper(self, c):
        assert ct.valid(c); self.c = tuple(c); self.set.append(self.c)
    def move(self, pos, speed): self.pos = pos
    def noise(self, n): return self.rng.normal(0, 60, (n, 3)) + [0, 0, 9810]
    def record_still(self, s):
        return self.noise(int(s * self.fs)), s, 0
    def record_move(self, pos, v):
        d, sign = abs(pos - self.pos), 1 if pos > self.pos else -1
        self.pos = pos
        lat, tail, ta = self.rng.uniform(0.01, 0.06), self.rng.uniform(0.005, 0.03), v / self.accel
        T = d / v + ta
        n = int((lat + T + tail) * self.fs)
        t = np.arange(n) / self.fs - lat
        a = self.noise(n)
        s = np.where(t < 0, 0, np.where(t < ta, .5 * self.accel * t ** 2, np.where(t < T - ta, v * (t - ta / 2),
            d - .5 * self.accel * np.clip(T - t, 0, None) ** 2)))
        x = np.where((t > 0) & (t < ta), self.accel, 0) - np.where((t > T - ta) & (t < T), self.accel, 0)
        x = x * sign * 1.0
        w = 2 * math.pi * v / ct.PERIOD_MM
        drift = self.rng.normal(1, 0.04)
        moving = (t > 0) & (t < T)
        for h, um in zip((1, 2, 4), (3.0, 1.5, 1.0)):
            amp = um * 1e-3 * self.model(self.c, v) * drift * (h * w) ** 2
            x += moving * amp * np.sin(2 * math.pi * h * s / ct.PERIOD_MM + h)
        x += moving * 200 * np.sin(2 * math.pi * 3 * s / 2.0)     # belt teeth, 4 % beside harmonic 1
        for _ in range(self.clicks(self.c)):
            x[int(n * self.rng.uniform(.4, .6))] += 150000
        a[:, self.col] += x
        return a, tail, 0


def tune(model, seed=1, **kw):
    lines = []
    rig = SimRig(model, seed, **kw)
    t = ct.Tuner(rig, 'X', (3, 5, 1, 2), list(range(30, 121, 10)), seed=seed, out=lines.append)
    r = t.run()
    return r, t, lines

res = lambda v: 1 + 2 * math.exp(-((v - 70) / 12) ** 2)
hyst = lambda c, v: res(v) * (1 - 0.05 * (min(ct.hysteresis(c), 8) - 4))
r, t, lines = tune(hyst)
print('\n'.join(lines))
check('better hysteresis found: %s' % (r,), r is not None and ct.hysteresis(r) >= 8)
check('sensor axis found', t.col == 1)
check('tuned at the 70 mm/s peak', any('tuning at' in l and '70' in l for l in lines))
r_acc = [tune(hyst, seed=s, accel=a)[0] for s, a in ((2, 600.0), (3, 7000.0))]
check('any acceleration', all(q is not None and ct.hysteresis(q) >= 8 for q in r_acc))

wrong = [s for s in range(12) if tune(lambda c, v: res(v), seed=100 + s)[0] is not None]
check('no effect: current setting kept in 12 of 12 runs (wrong: %s)' % wrong, not wrong)
check('stock best: kept', tune(lambda c, v: res(v) * (1 if c == (3, 5, 1, 2) else 1.2))[0] is None)
trade = lambda c, v: res(v) * (1 if c == (3, 5, 1, 2) else (1.5 if v == 70 else 0.6))
check('better on average, worse at 70 mm/s: refused', tune(trade)[0] is None)
r = tune(hyst, clicks=lambda c: 2 if ct.hysteresis(c) >= 8 else 0)[0]
check('clicking settings refused: %s' % (r,), r is not None and ct.hysteresis(r) < 8)
r, t, lines = tune(lambda c, v: 0.0)
check('no ripple: nothing to gain', r is None and any('too small' in l for l in lines))
used = {c for s in range(3) for c in tune(hyst, seed=s)[1].rig.set}
check('never TOFF < 2 or an audible chopper', all(c[0] >= 2 and ct.chop_hz(c) >= ct.AUDIBLE_HZ for c in used))
for bad in ('0,5,1,2', '1,5,1,2', '3,7,15,2', '3,5,1', 'x'):
    try:
        ct.parse_setting(bad); check('refuse ' + bad, False)
    except Exception:
        pass
# absolute calibration: 3 um amplitude = 2.12 um RMS at harmonic 1 only
fs, v = 1600.0, 60.0
tt = np.arange(int(1.5 * fs)) / fs
w = 2 * math.pi * v / ct.PERIOD_MM
a = np.zeros((len(tt), 3)); a[:, 0] = 3e-3 * w * w * np.sin(w * tt)
m = ct.measure(a, fs, v, 0, np.zeros((8000, 3)))
check('ripple in um: %.2f (2.12)' % m['ripple'], abs(m['ripple'] - 2.12) < 0.05)

# --- serial side, over a pseudo terminal ---
try:
    import pty, serial
except ImportError:
    print('pyserial or pty missing: serial test skipped')
    sys.exit(1 if fails or os.environ.get('CI') else 0)

got, mode = [], {'fail_at': None, 'home': 'ok'}
master, slave = pty.openpty()
import tty; tty.setraw(slave); tty.setraw(master)
def printer():
    buf = b''
    while True:
        try: buf += os.read(master, 256)
        except OSError: return
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            line = line.decode().strip()
            if not line: continue
            got.append(line)
            os.write(master, b'echo:MMU2:>R8*81.\nT:21.0 /0.0 B:21.0 /0.0 @:0 B@:0\n')
            if line.startswith('M975'):
                os.write(master, b'echo:busy: processing\nSHAKE BEGIN X\nSHAKE END X ok\n' if mode['home'] == 'ok' else b'SHAKE END ? failed: home first\n')
            if mode['fail_at'] and line.startswith(mode['fail_at']):
                mode['fail_at'] = None
                os.write(master, b'Error:Printer halted\n'); continue
            os.write(master, b'ok\n')
threading.Thread(target=printer, daemon=True).start()

class FakeSensor:
    def start(self): self.t = time.monotonic()
    def stop(self): return np.zeros((10, 3)), 1.0, time.monotonic(), 0
port = os.ttyname(slave)
p = ct.Printer(port)
rig = ct.Rig('X', p, FakeSensor())
rig.check()
rig.set_chopper((3, 5, 3, 2)); rig.record_move(100, 60)
check('commands: %s' % got, got == ['M975 X S40 E40', 'M400', 'TMC_SET_CHOP_X 3 5 3 2', 'G1 X100.00 F3600', 'M400'])
mode['home'] = 'no'
try: rig.check(); check('not homed refused', False)
except ct.PrinterError as e: check('not homed refused: %s' % e, 'home first' in str(e))

# S2DW: a simulated board streaming in real time as s2dw_usb/main.c does. The end of a move
# must be found at the right sample (the evaluation keeps 80 ms away from it), run after run.
m2, s2 = pty.openpty()
tty.setraw(s2); tty.setraw(m2)
level = {'v': 0}
def board():
    import select
    on, n, t0 = False, 0, 0.0
    while True:
        if select.select([m2], [], [], 0.003)[0]:
            for ch in os.read(m2, 64).decode():
                if ch == 'i': os.write(m2, b'S2DW LIS2DW12 id=0x44 (ok) spi=hw\n')
                if ch == 's': on, n, t0 = True, 0, time.monotonic(); os.write(m2, b'STARTED\n')
                if ch == 'x': on = False; os.write(m2, b'STOPPED %d samples 0 overflows\n' % n)
        now = time.monotonic()
        k = int((now - t0) * 1600) - n
        if on and k >= 8:
            n += k
            os.write(m2, b'%d 5 2000\n' % level['v'] * k + b'T %d %d\n' % (now * 1e6, n))
threading.Thread(target=board, daemon=True).start()
s2dw = ct.S2dw(os.ttyname(s2))
errs = []
for i in range(4):
    level['v'] = 1000
    s2dw.start(); time.sleep(0.5)
    level['v'], t_end = 0, time.monotonic()
    time.sleep(0.02)
    a, dur, t_last, lost = s2dw.stop()
    fs = len(a) / dur
    edge = np.flatnonzero(a[:, 0] > 0)[-1]
    errs.append((edge - (len(a) - (t_last - t_end) * fs)) / fs * 1000)
check('S2DW: %.0f samples/s, end of the move found within %.0f ms' % (fs, max(map(abs, errs))), abs(fs - 1600) < 40 and max(map(abs, errs)) < 40)

# the whole program: an error in the middle must leave the current setting active
mode.update(home='ok', fail_at='G1 X220'); got.clear()
p.close()
ct.Adxl = lambda rate, spi: FakeSensor()
FakeSensor.stop = lambda s: (np.random.default_rng(0).normal(0, 50, (8000, 3)), 5.0, time.monotonic(), 0)
real_sleep = time.sleep
ct.time.sleep = lambda s: real_sleep(min(s, 0.3))
sys.argv = ['chopper_tune.py', 'X', '--port', port, '--sensor', 'adxl', '--yes', '--current', 'quiet']
code = ct.main()
check('error in a move: exit 1, last command restores: %s' % got[-1], code == 1 and got[-1] == 'TMC_SET_CHOP_X 3 3 1 2')

# killed / SSH connection lost during a move
import signal
real_move = ct.Rig.move
def killed(self, pos, speed):
    if len(got) > 8: os.kill(os.getpid(), signal.SIGHUP)
    return real_move(self, pos, speed)
ct.Rig.move = killed
got.clear()
code = ct.main()
check('connection lost: exit 1, last command restores: %s' % got[-1], code == 1 and got[-1] == 'TMC_SET_CHOP_X 3 3 1 2')
print('%d failed' % fails)
sys.exit(1 if fails else 0)
