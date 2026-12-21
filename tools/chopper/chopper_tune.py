#!/usr/bin/env python3
"""Find the X / Y spreadCycle chopper setting with the least motor vibration, by measurement.

usage: chopper_tune.py X|Y [--port PORT] [--sensor adxl|s2dw] [--current SETTING]
       chopper_tune.py X --dry-run        (show the plan and the time, nothing moves)

Runs on the Raspberry Pi (or a laptop with the S2DW) next to the printer; the printer needs no
new firmware: the settings are changed with TMC_SET_CHOP_X / _Y, which lasts until the next
restart. Nothing is stored. The setting given with --current is restored at the end, also after
Ctrl-C or an error. Setup, wiring and safety: docs/CHOPPER.md.
Needs: python3-numpy python3-serial (and python3-spidev for the ADXL345).

A setting is written as in TMC_SET_CHOP: toff,hstr,hend,tbl (register values).
Effective hysteresis = (hstr + 1) + (hend - 3).

Method (after github.com/anton-vinogradov/chopper-autotune, MIT; no code taken over):
 1. scan:   constant speed moves with the current setting, to find the speeds that shake most
 2. search: hysteresis first, then TOFF and TBL, against the current setting measured in between
 3. verify: the best two against the current setting, in random order, several rounds
A change is only recommended if it is better by more than the scatter of the measurement.
"""
import argparse, glob, json, math, os, random, signal, sys, threading, time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'shaker'))

PRESETS = {'default': (3, 5, 1, 2), 'quiet': (3, 3, 1, 2), 'quieter': (3, 2, 0, 2), 'lowfreq': (4, 4, 1, 2)}
FCLK = 12e6
# One electrical period = 4 full steps = 64 microsteps (1/16) at 100 steps/mm. The ripple of the
# motor repeats with it: harmonics 1, 2 and 4 (4 = once per full step).
PERIOD_MM = 0.64
HARMONICS = (1, 2, 4)
TRAVEL = {'X': (30.0, 220.0), 'Y': (15.0, 195.0)}
MIN_ACCEL = 500.0       # mm/s^2, assumed lower limit of the travel acceleration (default: 1250)
GUARD_S = 0.08          # kept away from both ends of the constant speed part
AUDIBLE_HZ = 30000.0    # settings with a lower (estimated) chopper frequency are not tried


def hysteresis(c):
    return (c[1] + 1) + (c[2] - 3)


def chop_hz(c):
    """upper limit of the chopper frequency (two blank times and two slow decays per cycle)"""
    return FCLK / (2 * ((16, 24, 32, 40)[c[3]] + 24 + 32 * c[0]))


def valid(c):
    """TOFF 0 switches the motor off, TOFF 1 needs TBL >= 2 and runs hot: neither is allowed"""
    return (len(c) == 4 and 2 <= c[0] <= 15 and 0 <= c[1] <= 7 and 0 <= c[2] <= 15 and 0 <= c[3] <= 3
            and hysteresis(c) <= 16)


def text(c):
    return '%d %d %d %d' % tuple(c)


def parse_setting(s):
    if s.lower() in PRESETS:
        return PRESETS[s.lower()]
    try:
        c = tuple(int(v) for v in s.replace(',', ' ').split())
    except ValueError:
        c = ()
    if not valid(c):
        raise argparse.ArgumentTypeError('%r: a preset (%s) or toff,hstr,hend,tbl with toff 2..15' % (s, ', '.join(PRESETS)))
    return c


# ---------------------------------------------------------------------------------------------
# printer and sensors

class PrinterError(Exception):
    pass


def port_users(port):
    """other processes that have the port open (OctoPrint): both would read half of the replies"""
    real, users = os.path.realpath(port), set()
    for fd in glob.glob('/proc/[0-9]*/fd/*'):
        try:
            if os.path.realpath(fd) == real:
                pid = fd.split('/')[2]
                if int(pid) != os.getpid():
                    with open('/proc/%s/comm' % pid) as f:
                        users.add('%s (pid %s)' % (f.read().strip(), pid))
        except OSError:
            pass
    return sorted(users)


class Printer:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 115200, timeout=0.2)
        time.sleep(1.0)
        self.s.reset_input_buffer()
        # get in step with the replies
        self.s.write(b'\n')
        time.sleep(0.3)
        self.s.reset_input_buffer()

    def cmd(self, line, timeout=30.0):
        """send a line, wait for its ok; returns the other lines the printer sent meanwhile"""
        self.s.write((line + '\n').encode())
        out, t_end = [], time.monotonic() + timeout
        while time.monotonic() < t_end:
            r = self.s.readline().decode(errors='replace').strip()
            if r == 'ok' or r.startswith('ok '):
                return out
            if r.startswith('Error:') or r == 'start' or r.startswith('Resend'):
                raise PrinterError('the printer answered %r to %r' % (r, line))
            if 'busy' in r:
                t_end = time.monotonic() + timeout
            if r:
                out.append(r)
        raise PrinterError('no answer to %r in %.0f s' % (line, timeout))

    def close(self):
        self.s.close()


class Adxl:
    def __init__(self, rate, spi):
        import adxl345_pi
        self.m = adxl345_pi
        bus, dev = (int(v) for v in spi.split('.'))
        self.dev = adxl345_pi.ADXL345(bus, dev, rate)

    def start(self):
        self.samples, self.info, self.ev = [], {}, threading.Event()
        self.th = threading.Thread(target=self.m.record, args=(self.dev, self.ev, self.samples, self.info), daemon=True)
        self.th.start()

    def stop(self):
        """returns samples (mm/s^2), duration (s), time of the last sample, lost samples"""
        self.ev.set()
        self.th.join(5)
        if 't1' not in self.info:
            raise PrinterError('the accelerometer stopped answering')
        i = self.info
        return np.array(self.samples, float).reshape(-1, 3) * self.m.LSB_MM_S2, i['t1'] - i['t0'], i['t1'], i['overruns']


class S2dw:
    def __init__(self, port):
        import laptop_s2dw
        self.m = laptop_s2dw
        port = port or laptop_s2dw.find_ports()[0]
        if not port:
            raise SystemExit('S2DW not found (USB id 2e8a): plugged in and flashed with s2dw_usb.uf2?')
        self.dev = laptop_s2dw.Sensor(port)
        self.dev.command('i', 'S2DW')

    def start(self):
        d = self.dev
        d.samples, d.marks, d.overflows = [], [], 0
        d.start()
        self.t0 = time.monotonic()

    def stop(self):
        t1 = time.monotonic()
        self.dev.stop()
        d = self.dev
        return np.array(d.samples, float).reshape(-1, 3) * self.m.SCALE, len(d.samples) / d.rate(), t1, d.overflows


class Rig:
    """the real printer and sensor"""
    def __init__(self, axis, printer, sensor):
        self.axis, self.p, self.sensor = axis, printer, sensor

    def check(self):
        """M975 refuses to shake unless the printer is idle, homed and in Normal mode. It also
        lifts the nozzle to 50 mm and moves to the middle: a short shake is the start test."""
        out = self.p.cmd('M975 %s S40 E40' % self.axis, timeout=60)
        end = [l for l in out if 'SHAKE END' in l]
        if not end:
            raise PrinterError('the printer did not shake: printing, or a firmware without M975')
        if not end[-1].endswith('ok'):
            raise PrinterError(end[-1])

    def set_chopper(self, c):
        assert valid(c)
        self.p.cmd('M400')
        self.p.cmd('TMC_SET_CHOP_%s %s' % (self.axis, text(c)))

    def move(self, pos, speed):
        self.p.cmd('G1 %s%.2f F%d' % (self.axis, pos, round(speed * 60)))
        self.p.cmd('M400')
        return time.monotonic()

    def prepare(self):
        self.p.cmd('G90')

    def record_still(self, seconds):
        self.sensor.start()
        time.sleep(seconds)
        a, dur, _, lost = self.sensor.stop()
        return a, dur, lost

    def record_move(self, pos, speed):
        """returns samples, time from the end of the move to the last sample, lost samples"""
        self.sensor.start()
        try:
            t_end = self.move(pos, speed)
        except BaseException:
            try:
                self.sensor.stop()
            except Exception:
                pass
            raise
        a, _, t_last, lost = self.sensor.stop()
        return a, t_last - t_end, lost


# ---------------------------------------------------------------------------------------------
# analysis

def cruise(a, fs, tail, dist, speed):
    """the samples of the constant speed part. Only the end of the move is known (M400): for any
    acceleration >= MIN_ACCEL the speed is constant from end - dist/speed to end - speed/MIN_ACCEL"""
    end = len(a) - tail * fs
    i0 = int(math.ceil(end - (dist / speed - GUARD_S) * fs))
    i1 = int(end - (speed / MIN_ACCEL + GUARD_S) * fs)
    if i0 < 0 or i1 - i0 < 0.25 * fs:
        raise PrinterError('recording too short at %.0f mm/s (%d samples)' % (speed, len(a)))
    return a[i0:i1]


def line_power(x, fs, freq):
    """mean square of the part of x around freq. The band is narrow on purpose: the 3rd harmonic
    of the belt teeth (2 mm / 3 = 0.667 mm) is only 4 % away from the motor's 0.64 mm."""
    n = len(x)
    w = np.hanning(n)
    spec = np.abs(np.fft.rfft((x - x.mean()) * w)) ** 2 * 2 / (n * np.sum(w * w))
    f = np.arange(len(spec)) * fs / n
    return float(spec[np.abs(f - freq) <= 0.006 * freq + 2.0 * fs / n].sum())


def measure(a, fs, speed, col, still):
    """motor ripple (um RMS, displacement along the axis), all vibration (mm/s^2 RMS), clicks"""
    x = a[:, col]
    ripple = noise = 0.0
    for h in HARMONICS:
        f = h * speed / PERIOD_MM
        if f > 0.42 * fs:
            continue
        k = (1000.0 / (2 * math.pi * f) ** 2) ** 2
        m = min(len(x), len(still))
        p, q = line_power(x, fs, f) * k, line_power(still[:m, col], fs, f) * k
        ripple += max(p - q, 0.0)
        noise += q
    d = np.abs(x - np.median(x))
    over = np.flatnonzero(d > 15 * max(np.median(d), 1.0))
    clicks = 0 if len(over) == 0 else 1 + int(np.count_nonzero(np.diff(over) > 0.01 * fs))
    return {'ripple': math.sqrt(ripple), 'noise': math.sqrt(noise), 'rms': float(np.std(x)), 'clicks': clicks}


def log_ratio(a, b, key):
    return math.log(max(a[key], 1e-3) / max(b[key], 1e-3))


def pct(l):
    return 100 * (math.exp(l) - 1)


# ---------------------------------------------------------------------------------------------

class Tuner:
    def __init__(self, rig, axis, ref, speeds, rounds=4, seed=None, out=print):
        self.rig, self.axis, self.ref, self.speeds, self.rounds, self.out = rig, axis, tuple(ref), speeds, rounds, out
        self.rng = random.Random(seed)
        self.lo, self.hi = TRAVEL[axis]
        self.log, self.col, self.lost = [], None, 0

    # one stroke up and one down at every speed
    def strokes(self, c, speeds, stage):
        self.rig.set_chopper(c)
        res = {}
        for v in speeds:
            for d, target in (('+', self.hi), ('-', self.lo)):
                a, tail, lost = self.rig.record_move(target, v)
                self.lost += lost
                if self.col is None:            # the sensor axis along the motion: it sees the acceleration
                    self.col = int(np.argmax(np.std(a, axis=0)))
                m = measure(cruise(a, self.fs, tail, self.hi - self.lo, v), self.fs, v, self.col, self.still)
                res[(v, d)] = m
                self.log.append(dict(m, stage=stage, setting=list(c), speed=v, dir=d))
        return res

    def seconds(self, speeds):
        return sum(2 * ((self.hi - self.lo) / v + v / 1000.0 + 0.15) for v in speeds)

    def plan_seconds(self):
        third = sorted(self.speeds)[len(self.speeds) // 3]
        # scan + (6 + 5 settings and 5 references) x 3 speeds + rounds x 3 settings x 5 speeds
        return 15 + self.seconds(self.speeds) + 16 * self.seconds([third] * 3) + 3 * self.rounds * self.seconds([third] * 5)

    def pick_speeds(self, scan):
        level = {v: math.hypot(scan[(v, '+')]['ripple'], scan[(v, '-')]['ripple']) for v in self.speeds}
        best = []
        for v in sorted(level, key=level.get, reverse=True):
            if all(abs(v - b) >= 15 for b in best):
                best.append(v)
            if len(best) == 3:
                break
        rest = [v for v in self.speeds if v not in best]
        extra = [rest[len(rest) // 4], rest[(3 * len(rest)) // 4]] if len(rest) >= 2 else rest
        return sorted(best), sorted(set(best + extra))

    def search(self, cands, speeds, refs, results):
        """measure the candidates; the reference again after every third one (drift)"""
        for i, c in enumerate(cands):
            if i % 3 == 0:
                refs.append(self.strokes(self.ref, speeds, 'search'))
            results[c] = self.strokes(c, speeds, 'search')
            self.out('  %-10s hysteresis %2d, <= %2.0f kHz: ripple %+4.0f %%, all vibration %+4.0f %%%s' % (
                (text(c), hysteresis(c), chop_hz(c) / 1000) + tuple(pct(self.score(results[c], refs, k)) for k in ('ripple', 'rms'))
                + (', clicks' if self.clicks(results[c]) > max(map(self.clicks, refs)) else '',)))

    @staticmethod
    def clicks(res):
        return sum(m['clicks'] for m in res.values())

    @staticmethod
    def score(res, refs, key='ripple'):
        return float(np.mean([log_ratio(res[k], r[k], key) for r in refs for k in res]))

    def rank(self, results, refs):
        limit = max(map(self.clicks, refs))
        return sorted((c for c in results if self.clicks(results[c]) <= limit), key=lambda c: self.score(results[c], refs))

    def run(self):
        out = self.out
        self.rig.prepare()
        self.rig.set_chopper(self.ref)
        self.rig.move(self.lo, 80)
        self.still, dur, lost = self.rig.record_still(5.0)
        self.lost += lost
        if len(self.still) < 500:
            raise PrinterError('only %d samples in 5 s: check the sensor (adxl345_pi.py --test)' % len(self.still))
        self.fs = len(self.still) / dur
        out('sensor: %.0f samples/s' % self.fs)

        out('\n1. speeds, with the current setting %s' % text(self.ref))
        scan = self.strokes(self.ref, self.speeds, 'scan')
        for v in self.speeds:
            p, m = scan[(v, '+')], scan[(v, '-')]
            out('  %3d mm/s: motor ripple %5.2f / %5.2f um, all vibration %4.0f / %4.0f mm/s2' % (v, p['ripple'], m['ripple'], p['rms'], m['rms']))
        speeds, all_speeds = self.pick_speeds(scan)
        weak = [m for (v, d), m in scan.items() if v in speeds and m['ripple'] < 2 * m['noise']]
        if len(weak) > len(speeds):
            return self.finish(None, 'The motor ripple is too small to measure with this sensor: there is nothing to gain.')
        out('  tuning at %s mm/s' % ', '.join(map(str, speeds)))

        out('\n2. search (change against the current setting, minus = less)')
        refs, results = [], {}
        t, _, _, b = self.ref
        hyst = [(t, 3, 1, b), (t, 5, 3, b), (t, 5, 5, b), (t, 2, 8, b), (t, 5, 7, b), (t, 3, 11, b)]
        self.search([c for c in hyst if valid(c) and c != self.ref], speeds, refs, results)
        ranked = self.rank(results, refs)
        best = ranked[0] if ranked and self.score(results[ranked[0]], refs) < 0 else self.ref
        timing = [(tt, best[1], best[2], bb) for tt in (2, 3, 4) for bb in (1, 2)]
        self.search([c for c in timing if c != self.ref and c not in results and valid(c) and chop_hz(c) >= AUDIBLE_HZ], speeds, refs, results)
        finalists = [c for c in self.rank(results, refs) if self.score(results[c], refs) < 0][:2]
        if not finalists:
            return self.finish(None, 'No setting was better than the current one.')

        out('\n3. verify %s, %d rounds in random order' % (' and '.join(text(c) for c in finalists), self.rounds))
        rounds = []
        for i in range(self.rounds):
            order = [self.ref] + finalists
            self.rng.shuffle(order)
            r = {}
            for c in order:
                r[c] = self.strokes(c, all_speeds, 'verify')
            rounds.append(r)
            out('  round %d: %s' % (i + 1, ', '.join('%s %+.0f %%' % (text(c), pct(self.score(r[c], [r[self.ref]]))) for c in finalists)))
        good = []
        for c in finalists:
            ok, mean = self.judge(c, rounds)
            if ok:
                good.append((mean, c))
        if not good:
            return self.finish(None, 'No setting was clearly better than the current one.')
        mean, c = min(good)
        return self.finish(c, 'Less motor ripple: %+.0f %%.' % pct(mean))

    def judge(self, c, rounds):
        s = [self.score(r[c], [r[self.ref]]) for r in rounds]
        mean, se = float(np.mean(s)), float(np.std(s, ddof=1) / math.sqrt(len(s)))
        t95 = {2: 6.31, 3: 2.92, 4: 2.35, 5: 2.13, 6: 2.02}.get(len(s), 1.9)    # one sided
        spots = {k: float(np.mean([log_ratio(r[c][k], r[self.ref][k], 'ripple') for r in rounds])) for k in rounds[0][c]}
        rms = float(np.mean([self.score(r[c], [r[self.ref]], 'rms') for r in rounds]))
        worst = max(spots, key=spots.get)
        why = []
        if mean > math.log(0.95) or mean + t95 * se > 0:
            why.append('not clearly better')
        if spots[worst] > math.log(1.10):
            why.append('worse at %d mm/s (%s)' % worst)
        if rms > math.log(1.05):
            why.append('more vibration in total')
        if sum(self.clicks(r[c]) for r in rounds) > sum(self.clicks(r[self.ref]) for r in rounds) + 1:
            why.append('clicks')
        self.out('  %s: ripple %+.0f %% (+-%.0f), worst %+.0f %% at %d mm/s, all vibration %+.0f %%: %s' % (
            text(c), pct(mean), 100 * t95 * se, pct(spots[worst]), worst[0], pct(rms), ', '.join(why) or 'better'))
        return not why, mean

    def finish(self, c, why):
        self.out('\nresult: ' + why)
        if self.lost:
            self.out('note: the sensor lost samples %d times (Pi too busy?): repeat with a lower --rate' % self.lost)
        if c is None:
            self.out('Keep the current setting %s.' % text(self.ref))
        else:
            self.out('Try it (until the next restart), or put the line into the start G-code to keep it:\n\n'
                     '    TMC_SET_CHOP_%s %s\n\nListen to the motor and compare a test print before you keep it.' % (self.axis, text(c)))
        return c


def main():
    ap = argparse.ArgumentParser(description='Measure and tune the X / Y chopper setting. See docs/CHOPPER.md.')
    ap.add_argument('axis', type=str.upper, choices=['X', 'Y'])
    ap.add_argument('--port', help='printer (default: found by its USB id)')
    ap.add_argument('--sensor', choices=['adxl', 's2dw'], help='default: the S2DW if one is plugged in, else the ADXL345 on SPI')
    ap.add_argument('--sensor-port', help='S2DW: serial port, if it is not found')
    ap.add_argument('--spi', default='0.0', help='ADXL345: bus.device')
    ap.add_argument('--rate', type=int, default=1600, choices=[800, 1600, 3200], help='ADXL345: samples per second')
    ap.add_argument('--current', type=parse_setting, default=PRESETS['default'],
                    help='the setting in use, restored at the end: default, quiet, quieter, lowfreq (Settings > Motor current) or toff,hstr,hend,tbl')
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
    if not (len(speeds) >= 4 and 20 <= v0 and v1 <= 150):
        ap.error('--speeds: from:to:step, 20 to 150 mm/s, at least 4 speeds')
    if not 2 <= a.rounds <= 6:
        ap.error('--rounds: 2 to 6')

    name = 'chopper_%s_%s' % (a.axis.lower(), time.strftime('%Y%m%d_%H%M%S'))
    plan = Tuner(None, a.axis, a.current, speeds, a.rounds)
    print('%s: moves from %.0f to %.0f mm at %d to %d mm/s, nozzle 50 mm up, about %.0f min.' % (
        a.axis, *TRAVEL[a.axis], v0, v1, plan.plan_seconds() / 60))
    print('Current setting: %s (restored at the end).' % text(a.current))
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
    print('printer %s, sensor %s' % (a.port, 'S2DW ' + a.sensor_port if a.sensor == 's2dw' else 'ADXL345 on SPI ' + a.spi))
    users = port_users(a.port)
    if users:
        raise SystemExit('%s is in use by %s: disconnect OctoPrint (or close the slicer) first' % (a.port, ', '.join(users)))
    if not a.yes:
        print('Homed BEFORE the sensor was mounted? Normal mode? Sensor fixed %s, its cable free over the whole travel?'
              % ('on the nozzle carriage' if a.axis == 'X' else 'on the bed'))
        if input('Stay at the printer. Type yes to start: ').strip().lower() != 'yes':
            return 1

    sensor = Adxl(a.rate, a.spi) if a.sensor == 'adxl' else S2dw(a.sensor_port)
    printer = Printer(a.port)
    rig = Rig(a.axis, printer, sensor)
    tuner = Tuner(rig, a.axis, a.current, speeds, a.rounds)
    def interrupted(*_):
        raise KeyboardInterrupt
    for name_ in ('SIGTERM', 'SIGHUP'):         # killed, or the SSH connection was lost: restore, too
        if hasattr(signal, name_):
            signal.signal(getattr(signal, name_), interrupted)
    code, touched = 0, False
    try:
        rig.check()
        touched = True
        best = tuner.run()
        with open(name + '.json', 'w') as f:
            json.dump({'axis': a.axis, 'current': a.current, 'best': best, 'fs': tuner.fs, 'moves': tuner.log}, f, indent=1)
        print('measurements: %s.json' % name)
    except PrinterError as e:
        print('\nstopped: %s' % e)
        code = 1
    except KeyboardInterrupt:
        print('\nstopped')
        code = 1
    finally:
        for name_ in ('SIGTERM', 'SIGHUP', 'SIGINT'):   # nothing may interrupt the restore
            if hasattr(signal, name_):
                signal.signal(getattr(signal, name_), signal.SIG_IGN)
        if touched:
            restore(rig, a.current)
        printer.close()
    print('Take the sensor off and home the printer before the next print.')
    return code


def restore(rig, c):
    """back to the current setting; a reply that was still on its way (Ctrl-C) is read first"""
    err = None
    for _ in range(2):
        try:
            time.sleep(0.3)
            rig.p.s.reset_input_buffer()
            rig.set_chopper(c)
            rig.set_chopper(c)      # a late ok of the interrupted command may have confirmed the first one
            break
        except Exception as e:
            err = e
    else:
        print('NOT restored (%s): switch the printer off and on, that brings the stored setting back' % err)
        return False
    print('restored: TMC_SET_CHOP_%s %s' % (rig.axis, text(c)))
    return True


if __name__ == '__main__':
    sys.exit(main())
