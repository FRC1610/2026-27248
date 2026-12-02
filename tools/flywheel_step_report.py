"""Summarise Launcher Tuning step tests (launcher_*.csv from /sdcard/FIRST/data).

Usage:  python tools/flywheel_step_report.py launcher_20261201_190000.csv [more.csv ...]

For each step test in each file (rows with a test number and phase):
  SPINUP   0 -> target: time to 90 %, time to within 75 / 50 / 25 RPM, overshoot, and the
           steady error (mean and spread over the last 1.5 s of the phase)
  LOW      target -> target - drop: undershoot and time to within 25 RPM
  RECOVER  back up to the target (like recovering from a shot): time to within 75 / 50 / 25 RPM,
           overshoot, steady error
  COAST    power off: RPM lost in the first 1 s and time to half speed (inertia / friction;
           compare before and after a mass change)
Also the gains, the battery-voltage multiplier, battery volts and flywheel current.
Standard library only.
"""
import csv
import statistics
import sys


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float('nan')


def first_time_within(rows, target, tol):
    for r in rows:
        if abs(r['rpm'] - target) <= tol:
            return r['ps']
    return float('nan')


def settle_time(rows, target, tol):
    """Phase time after which the RPM stays within tol to the end of the phase."""
    last_out = None
    for r in rows:
        if abs(r['rpm'] - target) > tol:
            last_out = r['ps']
    if last_out is None:
        return rows[0]['ps'] if rows else float('nan')
    after = [r['ps'] for r in rows if r['ps'] > last_out]
    return after[0] if after else float('nan')


def steady(rows, target, window=1.5):
    if not rows:
        return float('nan'), float('nan')
    end = rows[-1]['ps']
    errs = [r['rpm'] - target for r in rows if r['ps'] >= end - window]
    if len(errs) < 2:
        return float('nan'), float('nan')
    return statistics.mean(errs), statistics.pstdev(errs)


def fmt(v, unit='', digits=2):
    return 'n/a' if v != v else ('%.*f%s' % (digits, v, unit))


def report(path):
    rows = list(csv.DictReader(open(path, newline='')))
    if not rows or 'phase' not in rows[0]:
        print('%s: no step-test columns (older log?)' % path)
        return
    tests = {}
    for r in rows:
        tn = num(r.get('test'))
        t = int(tn) if tn == tn else 0
        if t <= 0 or not r['phase']:
            continue
        tests.setdefault(t, {}).setdefault(r['phase'], []).append({
            'ps': num(r['phase_s']), 'rpm': num(r['actual_rpm']), 'sp': num(r['setpoint_rpm']),
            'amps': num(r['flywheel_amps']), 'v': num(r['battery_v']),
            'gains': (r['kP'], r['kI'], r['kD'], r['kF']), 'scale': num(r['pidf_scale']),
            't': num(r['t_s'])})
    if not tests:
        print('%s: no step tests in this file' % path)
        return
    print('=' * 72)
    print(path)
    for n in sorted(tests):
        ph = tests[n]
        complete = all(p in ph for p in ('SPINUP', 'LOW', 'RECOVER', 'COAST'))
        any_rows = next(iter(ph.values()))
        g = any_rows[0]['gains']
        scales = [r['scale'] for p in ph.values() for r in p if r['scale'] == r['scale']]
        volts = [r['v'] for p in ph.values() for r in p if r['v'] == r['v']]
        print('-' * 72)
        print('Test %d%s  gains P %s I %s D %s F %s  battery x%s  %s V' % (
            n, '' if complete else ' (INCOMPLETE/ABORTED)', *g,
            fmt(statistics.mean(scales) if scales else float('nan'), '', 3),
            fmt(statistics.mean(volts) if volts else float('nan'), '', 2)))
        loops = [b['t'] - a['t'] for p in ph.values() for a, b in zip(p, p[1:])]
        if loops:
            print('  loop: median %.1f ms' % (1000 * statistics.median(loops)))
        if 'SPINUP' in ph:
            s = ph['SPINUP']
            tgt = s[0]['sp']
            t90 = next((r['ps'] for r in s if r['rpm'] >= 0.9 * tgt), float('nan'))
            over = max(r['rpm'] for r in s) - tgt
            m, sd = steady(s, tgt)
            print('  SPINUP  0->%.0f: 90%% at %s; within 75/50/25 at %s / %s / %s; settled(25) %s;'
                  ' overshoot %s; steady %s +/- %s; peak %s A' % (
                      tgt, fmt(t90, ' s'), fmt(first_time_within(s, tgt, 75), ' s'),
                      fmt(first_time_within(s, tgt, 50), ' s'),
                      fmt(first_time_within(s, tgt, 25), ' s'), fmt(settle_time(s, tgt, 25), ' s'),
                      fmt(over, ' RPM', 0), fmt(m, ' RPM', 0), fmt(sd, '', 0),
                      fmt(max(r['amps'] for r in s), '', 1)))
        if 'LOW' in ph:
            s = ph['LOW']
            tgt = s[0]['sp']
            under = max(0.0, tgt - min(r["rpm"] for r in s))
            m, sd = steady(s, tgt, 1.0)
            print('  LOW     ->%.0f: undershoot %s; within 25 at %s; steady %s +/- %s' % (
                tgt, fmt(under, ' RPM', 0), fmt(first_time_within(s, tgt, 25), ' s'),
                fmt(m, ' RPM', 0), fmt(sd, '', 0)))
        if 'RECOVER' in ph:
            s = ph['RECOVER']
            tgt = s[0]['sp']
            over = max(r['rpm'] for r in s) - tgt
            m, sd = steady(s, tgt)
            print('  RECOVER ->%.0f: within 75/50/25 at %s / %s / %s; settled(25) %s; overshoot %s;'
                  ' steady %s +/- %s' % (
                      tgt, fmt(first_time_within(s, tgt, 75), ' s'),
                      fmt(first_time_within(s, tgt, 50), ' s'),
                      fmt(first_time_within(s, tgt, 25), ' s'), fmt(settle_time(s, tgt, 25), ' s'),
                      fmt(over, ' RPM', 0), fmt(m, ' RPM', 0), fmt(sd, '', 0)))
        if 'COAST' in ph:
            s = ph['COAST']
            start = s[0]['rpm']
            at1 = next((r['rpm'] for r in s if r['ps'] >= 1.0), float('nan'))
            half = next((r['ps'] for r in s if r['rpm'] <= start / 2), float('nan'))
            print('  COAST   from %.0f: lost %s in 1 s; half speed at %s (%s)' % (
                start, fmt(start - at1, ' RPM', 0), fmt(half, ' s'),
                'longer = more inertia or less friction' if half == half
                else 'did not reach half speed in the coast time'))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for p in sys.argv[1:]:
        report(p)
