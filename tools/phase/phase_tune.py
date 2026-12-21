#!/usr/bin/env python3
"""Measure and set the phase correction (M970 / M971) of the X or Y motor: less motor ripple.

usage: phase_tune.py X|Y [--port PORT] [--sensor adxl|s2dw]
       phase_tune.py X --dry-run        (show the plan and the time, nothing moves)

Needs the firmware for the Cheetah with M970, and the same sensor set-up as the chopper tuner
(ADXL345 on the Raspberry Pi, or the BTT S2DW on a laptop). Tune the chopper and the motor
current first: the correction is only valid for the setting it was measured with.
Instructions: docs/PHASE.md. Needs python3-numpy python3-serial (and python3-spidev).

Method (after github.com/tetsu97/klipper-phase-correction): the ripple of harmonic h is
|d + T c|^2 with the unknown ripple d, the response T and the correction c (complex numbers), a
parabola over c. Four runs with known corrections give all of it, for harmonics 1, 2 and 4 at
the same time; only the strength of the vibration is needed, not its phase. More runs around
the minimum refine it. At the end it is switched on and off in random order: only a clear
improvement at the measured speeds is kept, otherwise the previous state is restored.
"""
import argparse, cmath, json, math, os, random, re, signal, sys, time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'chopper'))
import chopper_tune as ct
from chopper_tune import PrinterError, HARMONICS, PERIOD_MM, TRAVEL, log_ratio, pct

NODES = 6                       # speeds the firmware can store
AMP_UNIT, ANGLE_UNIT = 0.05, 360 / 256
MAX_SUM, MAX_SLOPE = 10.5, 41.0  # electrical degrees: sum A and sum h*A (firmware: 11 and 43)
TEST_AMP = (3.0, 2.0, 1.0)      # electrical degrees; 1 degree = 1.8 um
DIRS = '+-'


def limit(c):
    """scale the three corrections of a speed to the limits of the firmware"""
    s = max(sum(map(abs, c)) / MAX_SUM, sum(h * abs(x) for h, x in zip(HARMONICS, c)) / MAX_SLOPE, 1.0)
    return [x / s for x in c]


def quantize(x):
    a, p = round(abs(x) / AMP_UNIT), round(math.degrees(cmath.phase(x)) / ANGLE_UNIT) % 256
    return (a, p) if a else (0, 0)


def value(a, p):
    return cmath.rect(a * AMP_UNIT, math.radians(p * ANGLE_UNIT))


def fit(obs):
    """obs: (correction, power). Least squares parabola power = a + b |c|^2 + u Re c + v Im c.
    Returns the best correction and the expected power there, or None if there is no response."""
    c = np.array([o[0] for o in obs])
    p = np.array([o[1] for o in obs])
    # the scatter of a power is proportional to it; a floor keeps small ones from dominating
    w = 1 / (p + 0.1 * np.median(p) + 1e-9)
    m = np.column_stack([np.ones(len(c)), np.abs(c) ** 2, c.real, c.imag])
    k, _, rank, _ = np.linalg.lstsq(m * w[:, None], p * w, rcond=None)
    if rank < 4 or k[1] <= 0:
        return None
    best = -complex(k[2], k[3]) / (2 * k[1])
    return best, float(k[0] - k[1] * abs(best) ** 2), float(k[0])


class PhaseTuner:
    def __init__(self, rig, axis, speeds, rounds=4, seed=None, out=print):
        self.rig, self.axis, self.speeds, self.rounds, self.out = rig, axis, speeds, rounds, out
        self.rng = random.Random(seed)
        self.lo, self.hi = TRAVEL[axis]
        self.col, self.lost, self.log = None, 0, []

    # --- printer ---
    def state(self, args=''):
        """send M970, returns the state text of the axis and its M971 lines"""
        lines = self.rig.p.cmd('M970' + args)
        pre = 'phase correction %s: ' % self.axis
        st = [l.split(pre, 1)[1] for l in lines if pre in l]
        if not st:
            raise PrinterError('no answer to M970: this needs the Cheetah firmware with phase correction')
        return st[-1], [m.group(0) for m in (re.search(r'M971 %s .*' % self.axis, l) for l in lines) if m]

    def switch(self, on):
        st, _ = self.state(' %s%d' % (self.axis, on))
        if on and st != 'on':
            raise PrinterError('the printer does not run the correction: ' + st)

    def load(self, table):
        """table[(speed, dir)] = corrections of the harmonics 1, 2, 4 (electrical degrees)"""
        for n, v in enumerate(self.nodes):
            for d in DIRS:
                q = [quantize(x) for x in limit(table[(v, d)])]
                r = self.rig.p.cmd('M971 %s S%d V%d D%d A%d:%d B%d:%d C%d:%d' % ((self.axis, n, v, DIRS.index(d)) + sum(q, ())))
                if any('?M971' in l for l in r):
                    raise PrinterError(' '.join(r))
                self.loaded[(v, d)] = [value(*x) for x in q]

    # --- measurement ---
    def strokes(self, speeds, stage):
        res = {}
        for v in speeds:
            for d, target in (('+', self.hi), ('-', self.lo)):
                a, tail, lost = self.rig.record_move(target, v)
                self.lost += lost
                if self.col is None:
                    self.col = int(np.argmax(np.std(a, axis=0)))
                x = ct.cruise(a, self.fs, tail, self.hi - self.lo, v)
                m = ct.measure(x, self.fs, v, self.col, self.still)
                m['power'] = []             # um^2 of each harmonic, None: too fast for the sensor
                for h in HARMONICS:
                    f = h * v / PERIOD_MM
                    k = (1000.0 / (2 * math.pi * f) ** 2) ** 2
                    n = min(len(x), len(self.still))
                    m['power'].append(None if f > 0.42 * self.fs else max(
                        ct.line_power(x[:, self.col], self.fs, f) - ct.line_power(self.still[:n, self.col], self.fs, f), 0.0) * k)
                res[(v, d)] = m
                self.log.append(dict(m, stage=stage, speed=v, dir=d))
        return res

    def pick_nodes(self, scan):
        level = {v: math.hypot(scan[(v, '+')]['ripple'], scan[(v, '-')]['ripple']) for v in self.speeds}
        best = [self.speeds[0], self.speeds[-1]]
        gap = (self.speeds[-1] - self.speeds[0]) / (NODES + 2.0)
        for v in sorted(level, key=level.get, reverse=True):
            if len(best) < NODES and all(abs(v - b) >= gap for b in best):
                best.append(v)
        return sorted(best)

    def run_tests(self, center, scale, turn, stage):
        """four runs: the center and three points around it, in random order"""
        order = [None, 0, 1, 2]
        self.rng.shuffle(order)
        for k in order:
            table = {}
            for key, c in center.items():
                # (the harmonics turn differently: their tests are independent)
                table[key] = [x if k is None else x + cmath.rect(scale * r, 2 * math.pi * (k * (1 if i != 1 else 2) / 3) + turn + i)
                              for i, (x, r) in enumerate(zip(c, TEST_AMP))]
            self.load(table)
            res = self.strokes(self.nodes, stage)
            for key, m in res.items():
                for i, p in enumerate(m['power']):
                    if p is not None:
                        self.obs[key][i].append((self.loaded[key][i], p))

    def solve(self):
        best = {}
        for key, per_h in self.obs.items():
            best[key] = []
            for i, obs in enumerate(per_h):
                r = fit(obs) if len(obs) >= 4 else None
                noise = 0.02 ** 2       # um^2: nothing to gain below 0.02 um
                if r is None or r[2] < noise or r[1] > 0.8 * r[2]:
                    best[key].append(0j)
                else:                   # (not far outside the tested points)
                    reach = 1.5 * max(abs(o[0]) for o in obs)
                    best[key].append(r[0] * min(1.0, reach / max(abs(r[0]), 1e-9)))
            best[key] = limit(best[key])
        return best

    def seconds(self, speeds):
        return sum(2 * ((self.hi - self.lo) / v + v / 1000.0 + 0.15) for v in speeds)

    def plan_seconds(self):
        nodes = [self.speeds[round(i * (len(self.speeds) - 1) / (NODES - 1))] for i in range(NODES)]
        return 15 + self.seconds(self.speeds) * (1 + 2 * self.rounds) + 16 * (self.seconds(nodes) + 2)

    def run(self):
        out = self.out
        self.rig.prepare()
        self.switch(0)
        self.rig.move(self.lo, 80)
        self.still, dur, lost = self.rig.record_still(5.0)
        self.lost += lost
        if len(self.still) < 500:
            raise PrinterError('only %d samples in 5 s: check the sensor' % len(self.still))
        self.fs = len(self.still) / dur
        out('sensor: %.0f samples/s' % self.fs)

        out('\n1. speeds, correction off')
        scan = self.strokes(self.speeds, 'scan')
        for v in self.speeds:
            p, m = scan[(v, '+')], scan[(v, '-')]
            out('  %3d mm/s: motor ripple %5.2f / %5.2f um, all vibration %4.0f / %4.0f mm/s2' % (v, p['ripple'], m['ripple'], p['rms'], m['rms']))
        if sum(m['ripple'] < 2 * m['noise'] for m in scan.values()) > len(scan) / 2:
            return self.finish(False, 'The motor ripple is too small to measure with this sensor: there is nothing to gain.')
        self.nodes = self.pick_nodes(scan)
        out('  measuring at %s mm/s' % ', '.join(map(str, self.nodes)))

        out('\n2. test corrections')
        keys = [(v, d) for v in self.nodes for d in DIRS]
        self.obs = {k: [[], [], []] for k in keys}
        self.loaded = {}
        zero = {k: [0j] * 3 for k in keys}
        self.rig.p.cmd('M971 %s R' % self.axis)
        self.load(zero)
        self.switch(1)
        self.run_tests(zero, 1.0, 0.0, 'test')
        self.run_tests(zero, 1.0, math.pi / 3, 'test')
        for step in (0.6, 0.4):
            best = self.solve()
            self.run_tests(best, step, 2 * step, 'refine')
        best = self.solve()
        self.load(best)
        for v, d in keys:
            out('  %3d mm/s %s: %s' % (v, d, ', '.join('H%d %4.1f um' % (h, abs(c) * PERIOD_MM * 1000 / 360) for h, c in zip(HARMONICS, self.loaded[(v, d)]))))
        if not any(abs(c) for k in keys for c in self.loaded[k]):
            return self.finish(False, 'The ripple does not follow the correction.')

        out('\n3. verify, %d rounds on and off in random order' % self.rounds)
        rounds = []
        for i in range(self.rounds):
            r, order = {}, [0, 1]
            self.rng.shuffle(order)
            for on in order:
                self.switch(on)
                r[on] = self.strokes(self.speeds, 'on' if on else 'off')
            rounds.append(r)
            out('  round %d: motor ripple %+.0f %%, all vibration %+.0f %%' % (i + 1, pct(self.score(r, 'ripple')), pct(self.score(r, 'rms'))))
        ok, why = self.judge(rounds)
        return self.finish(ok, why)

    @staticmethod
    def score(r, key):
        return float(np.mean([log_ratio(r[1][k], r[0][k], key) for k in r[0]]))

    def judge(self, rounds):
        s = [self.score(r, 'ripple') for r in rounds]
        mean, se = float(np.mean(s)), float(np.std(s, ddof=1) / math.sqrt(len(s)))
        t95 = {2: 6.31, 3: 2.92, 4: 2.35, 5: 2.13, 6: 2.02}.get(len(s), 1.9)
        # a speed counts as worse only if the ripple there matters at all
        big = float(np.median([r[0][k]['ripple'] for r in rounds for k in r[0]]))
        spots = {}
        for k in rounds[0][0]:
            on, off = (float(np.mean([r[i][k]['ripple'] for r in rounds])) for i in (1, 0))
            spots[k] = (on / max(off, 1e-3), on)
            self.out('  %3d mm/s %s: motor ripple %5.2f -> %5.2f um' % (k + (off, on)))
        rms = float(np.mean([self.score(r, 'rms') for r in rounds]))
        self.out('  mean: motor ripple %+.0f %% (+-%.0f), all vibration %+.0f %%' % (pct(mean), 100 * t95 * se, pct(rms)))
        bad = [k for k, (q, on) in spots.items() if q > 1.15 and on > 0.5 * big]
        if bad:
            return False, 'Worse at %s.' % ', '.join('%d mm/s (%s)' % k for k in bad)
        if mean > math.log(0.9) or mean + t95 * se > 0:
            return False, 'Not clearly better.'
        if rms > math.log(1.05):
            return False, 'More vibration in total.'
        return True, 'Motor ripple %+.0f %%, all vibration %+.0f %%.' % (pct(mean), pct(rms))

    def finish(self, ok, why):
        self.out('\nresult: ' + why)
        if self.lost:
            self.out('note: the sensor lost samples %d times (Pi too busy?): repeat with a lower --rate' % self.lost)
        if ok:
            self.switch(1)
            self.out('The correction is on until the next restart. To keep it, send:  M970 W')
        return ok

    def restore(self, saved):
        """the coefficients and the state from before"""
        st, lines = saved
        err = None
        for _ in range(3):      # (a reply that was still on its way may confirm the wrong line)
            try:
                time.sleep(0.3)
                if hasattr(self.rig.p, 's'):
                    self.rig.p.s.reset_input_buffer()
                self.rig.p.cmd('M970 %s0' % self.axis)
                self.rig.p.cmd('M971 %s R' % self.axis)
                for l in lines:
                    self.rig.p.cmd(l)
                # coefficients of another current / chopper setting must not become valid
                on = st not in ('off, disabled', 'off, no coefficients', 'off, bad coefficients') and 'changed' not in st
                if self.state(' %s%d' % (self.axis, on))[1] == lines:
                    self.out('restored: the phase correction as before')
                    return True
                err = 'the printer reports other values'
            except Exception as e:
                err = e
        self.out('NOT restored (%s): switch the printer off and on, that brings the stored state back' % err)
        return False


def main():
    ap = argparse.ArgumentParser(description='Measure and set the phase correction. See docs/PHASE.md.')
    ap.add_argument('axis', type=str.upper, choices=['X', 'Y'])
    ap.add_argument('--port', help='printer (default: found by its USB id)')
    ap.add_argument('--sensor', choices=['adxl', 's2dw'], help='default: the S2DW if one is plugged in, else the ADXL345 on SPI')
    ap.add_argument('--sensor-port', help='S2DW: serial port, if it is not found')
    ap.add_argument('--spi', default='0.0', help='ADXL345: bus.device')
    ap.add_argument('--rate', type=int, default=1600, choices=[800, 1600, 3200], help='ADXL345: samples per second')
    ap.add_argument('--speeds', default='30:120:10', help='from:to:step in mm/s')
    ap.add_argument('--rounds', type=int, default=4, help='of the final comparison (2..6)')
    ap.add_argument('--yes', action='store_true', help='do not ask before moving')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    try:
        v0, v1, dv = (int(v) for v in a.speeds.split(':'))
        speeds = list(range(v0, v1 + 1, dv))
    except ValueError:
        speeds = []
    if not (len(speeds) >= NODES and 20 <= v0 and v1 <= 150):
        ap.error('--speeds: from:to:step, 20 to 150 mm/s, at least %d speeds' % NODES)
    if not 2 <= a.rounds <= 6:
        ap.error('--rounds: 2 to 6')

    plan = PhaseTuner(None, a.axis, speeds, a.rounds)
    print('%s: moves from %.0f to %.0f mm at %d to %d mm/s, nozzle 50 mm up, about %.0f min.' % (
        a.axis, *TRAVEL[a.axis], v0, v1, plan.plan_seconds() / 60))
    if a.dry_run:
        return 0
    import laptop_s2dw
    s2dw_port, printer_port = laptop_s2dw.find_ports()
    a.sensor_port = a.sensor_port or s2dw_port
    a.sensor = a.sensor or ('s2dw' if a.sensor_port else 'adxl')
    if a.sensor == 'adxl' and not sys.platform.startswith('linux'):
        raise SystemExit('S2DW not found (USB id 2e8a): plugged in and flashed with s2dw_usb.uf2?')
    a.port = a.port or printer_port
    if not a.port:
        raise SystemExit('printer not found (USB id 0483): switched on and plugged in? Or give it with --port')
    users = ct.port_users(a.port)
    if users:
        raise SystemExit('%s is in use by %s: disconnect OctoPrint (or close the slicer) first' % (a.port, ', '.join(users)))
    if not a.yes:
        print('Homed BEFORE the sensor was mounted? Normal mode? Sensor fixed %s, its cable free over the whole travel?'
              % ('on the nozzle carriage' if a.axis == 'X' else 'on the bed'))
        if input('Stay at the printer. Type yes to start: ').strip().lower() != 'yes':
            return 1

    sensor = ct.Adxl(a.rate, a.spi) if a.sensor == 'adxl' else ct.S2dw(a.sensor_port)
    printer = ct.Printer(a.port)
    rig = ct.Rig(a.axis, printer, sensor)
    tuner = PhaseTuner(rig, a.axis, speeds, a.rounds)

    def interrupted(*_):
        raise KeyboardInterrupt
    for name in ('SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), interrupted)
    saved, ok, code = None, False, 0
    try:
        rig.check()
        saved = tuner.state()
        ok = tuner.run()
        name = 'phase_%s_%s.json' % (a.axis.lower(), time.strftime('%Y%m%d_%H%M%S'))
        with open(name, 'w') as f:
            json.dump({'axis': a.axis, 'better': ok, 'fs': tuner.fs, 'moves': tuner.log}, f, indent=1)
        print('measurements: ' + name)
    except PrinterError as e:
        print('\nstopped: %s' % e)
        code, ok = 1, False
    except KeyboardInterrupt:
        print('\nstopped')
        code, ok = 1, False
    finally:
        for name in ('SIGTERM', 'SIGHUP', 'SIGINT'):
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), signal.SIG_IGN)
        if saved and not ok:
            tuner.restore(saved)
        printer.close()
    print('Take the sensor off and home the printer before the next print.')
    return code


if __name__ == '__main__':
    sys.exit(main())
