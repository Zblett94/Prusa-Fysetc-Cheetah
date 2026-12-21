#!/usr/bin/env python3
"""Phase correction tuner against a simulated printer (M970 / M971 as in the firmware) and
sensor: the ripple goes down whatever its phase, nothing is recommended without an effect, and
the previous state comes back after an error."""
import cmath, math, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase_tune as pt

fails = 0
def check(name, ok):
    global fails
    print(('ok   ' if ok else 'FAIL ') + name)
    fails += not ok


class SimPrinter:
    def __init__(self): self.nodes, self.on, self.why, self.sent, self.fail_after = {}, 0, None, [], None
    def cmd(self, line, timeout=30):
        self.sent.append(line)
        if self.fail_after is not None and len(self.sent) > self.fail_after:
            self.fail_after = None
            raise pt.PrinterError('no answer')
        if line.startswith('M971'):
            if line.endswith(' R'): self.nodes, self.on = {}, 0; return []
            m = re.fullmatch(r'M971 X S(\d) V(\d+) D([01]) A(\d+):(\d+) B(\d+):(\d+) C(\d+):(\d+)', line)
            n, v, d, *q = map(int, m.groups())
            amp = q[0::2]
            assert n < 6 and max(q) < 256
            if sum(amp) > 220 or sum(a << i for i, a in enumerate(amp)) > 860: return ['?M971 correction too large']
            self.nodes.setdefault(n, [v, {}])
            self.nodes[n][0] = v; self.nodes[n][1][d] = q
            vs = [self.nodes[k][0] for k in sorted(self.nodes)]
            self.ok = vs == sorted(set(vs))
            return []
        if line.startswith('M970'):
            m = re.search(r'X([01])', line)
            if m: self.on = int(m.group(1))
            st = 'on' if self.on and self.nodes and self.ok and not self.why else 'off, ' + (
                'disabled' if not self.on else 'no coefficients' if not self.nodes else self.why or 'bad coefficients')
            return ['echo:phase correction X: ' + st] + ['echo:M971 X S%d V%d D%d A%d:%d B%d:%d C%d:%d' % ((n, v, d) + tuple(q))
                    for n, (v, dd) in sorted(self.nodes.items()) for d, q in sorted(dd.items())] + ['echo:phase correction Y: off, disabled']
        return []
    def corr(self, v, d):
        """the interpolation of the firmware, complex electrical degrees per harmonic"""
        if not (self.on and self.nodes): return [0j] * 3
        vs = [self.nodes[k][0] for k in sorted(self.nodes)]
        cs = [[pt.value(*self.nodes[k][1].get(d, [0] * 6)[2 * i:2 * i + 2]) for i in range(3)] for k in sorted(self.nodes)]
        return [complex(np.interp(v, vs, [c[i].real for c in cs]), np.interp(v, vs, [c[i].imag for c in cs])) for i in range(3)]


class SimRig:
    def __init__(self, seed, response=1.0, size=1.0, twist=0.02):
        self.p, self.rng = SimPrinter(), np.random.default_rng(seed)
        self.fs, self.pos, self.response, self.size, self.twist = 1583.0, 0.0, response, size, twist
        self.ph = self.rng.uniform(0, 2 * math.pi, (2, 3))
        self.lag = self.rng.uniform(0, 2 * math.pi, 3)
    def prepare(self): pass
    def move(self, pos, v): self.pos = pos
    def noise(self, n): return self.rng.normal(0, 60, (n, 3)) + [0, 0, 9810]
    def record_still(self, s): return self.noise(int(s * self.fs)), s, 0
    def record_move(self, pos, v):
        d = 0 if pos > self.pos else 1
        dist, self.pos = abs(pos - self.pos), pos
        ta = v / 1250.0
        T, lat, tail = dist / v + ta, self.rng.uniform(.01, .06), self.rng.uniform(.005, .03)
        t = np.arange(int((lat + T + tail) * self.fs)) / self.fs - lat
        s = np.where(t < ta, 625 * np.clip(t, 0, None) ** 2, np.where(t < T - ta, v * (t - ta / 2), dist - 625 * np.clip(T - t, 0, None) ** 2))
        a = self.noise(len(t))
        res = 1 + 2 * math.exp(-((v - 70) / 15) ** 2)
        for i, h in enumerate(pt.HARMONICS):
            # ripple of the motor (um) and the correction, both through the same mechanics
            f = h * v / .64
            z = self.size * (4.0, 2.5, .8)[i] * cmath.exp(1j * (self.ph[d][i] + self.twist * h * (v - 70)))
            z += self.response * self.p.corr(v, d)[i] * 640 / 360 * cmath.exp(1j * self.lag[i])
            z *= res * self.rng.normal(1, .04)
            a[:, 1] += ((t > 0) & (t < T)) * 1e-3 * (2 * math.pi * f) ** 2 * np.real(z * np.exp(2j * math.pi * h * s / .64))
        a[:, 1] += ((t > 0) & (t < T)) * 200 * np.sin(2 * math.pi * 3 * s / 2.0)
        return a, tail, 0


def tune(seed, **kw):
    lines, rig = [], SimRig(seed, **kw)
    t = pt.PhaseTuner(rig, 'X', list(range(30, 121, 10)), seed=seed, out=lines.append)
    return t.run(), t, lines

def gain(lines):
    m = [re.search(r'mean: motor ripple ([+-]\d+) %', l) for l in lines]
    return next((int(x.group(1)) for x in m if x), 0)

ok, t, lines = tune(1)
print('\n'.join(lines))
runs = [tune(s) for s in range(2, 7)]
g = [gain(r[2]) for r in runs]
check('ripple at least halved, any phase: %s %%' % ([gain(lines)] + g), ok and all(r[0] for r in runs) and max(g + [gain(lines)]) < -50)
check('left on', t.rig.p.on == 1)
check('nothing stored', not any('W' in c for c in t.rig.p.sent))
wrong = [s for s in range(8) if tune(50 + s, response=0.0)[0]]
check('motor does not follow: refused in 8 of 8 runs %s' % wrong, not wrong)
ok, t, lines = tune(9, size=0.0)
check('no ripple: refused', not ok)
c = [pt.value(200, 10), pt.value(100, 80), pt.value(150, 200)]
q = [pt.quantize(x)[0] for x in pt.limit(c)]
check('limits: %s' % q, sum(q) <= 220 and q[0] + 2 * q[1] + 4 * q[2] <= 860)

# an error in the middle: the previous coefficients and the state come back
for state in (1, 0):
    rig = SimRig(3)
    old = ['M971 X S0 V40 D0 A50:10 B0:0 C0:0', 'M971 X S0 V40 D1 A50:90 B0:0 C0:0']
    for l in old: rig.p.cmd(l)
    rig.p.cmd('M970 X%d' % state)
    t = pt.PhaseTuner(rig, 'X', list(range(30, 121, 10)), seed=3, out=lambda s: None)
    saved = t.state()
    rig.p.fail_after = 60
    try: t.run(); check('error expected', False)
    except pt.PrinterError: pass
    check('restored after an error (was %s)' % ('on' if state else 'off'), t.restore(saved) and t.state() == saved)
rig = SimRig(3)
rig.p.why = 'home first'
t = pt.PhaseTuner(rig, 'X', list(range(30, 121, 10)), seed=3, out=lambda s: None)
try: t.run(); check('home first', False)
except pt.PrinterError as e: check('refused by the printer: %s' % e, 'home first' in str(e))
print('%d failed' % fails)
sys.exit(1 if fails else 0)
