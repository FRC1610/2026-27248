"""Replay shot detection (peak-decay drop) on logs with different thresholds.

Main log: count detections near each ball passing the beam (BEAM_CLEAR pending events).
Launcher step-test log: count false detections while holding speed with no balls.
"""
import csv, sys

MAIN = sys.argv[1]
EVENTS = sys.argv[2]
LAUNCHER = sys.argv[3]
DECAY = 400.0
REARM = 150.0


def detect(samples, drop_th, confirm):
    """samples: list of (t, setpoint, actual). Returns detection times."""
    peak = 0.0
    armed = False
    below = 0
    out = []
    last_t = None
    for t, sp, act in samples:
        dt = 0 if last_t is None else t - last_t
        last_t = t
        if sp <= 0:
            armed = False
            peak = act
            below = 0
            continue
        peak = max(act, peak - DECAY * dt)
        drop = max(sp, peak) - act
        if armed and drop > drop_th:
            below += 1
            if below >= confirm:
                out.append(t)
                armed = False
                below = 0
                peak = act
        else:
            below = 0
            if not armed and sp - act < REARM:
                armed = True
    return out


main = [(float(r['t_s']), float(r['setpoint_rpm']), float(r['actual_rpm']))
        for r in csv.DictReader(open(MAIN))]
balls = [float(r['t_s']) for r in csv.DictReader(open(EVENTS))
         if r['event'] == 'BEAM_CLEAR' and float(r['setpoint_rpm']) > 0]
lt = []
for r in csv.DictReader(open(LAUNCHER)):
    ph, ps = r['phase'], float(r['phase_s'] or 0)
    hold = (ph == 'SPINUP' and ps > 2.5) or (ph == 'RECOVER' and ps > 1.0) or (ph == 'LOW' and ps > 1.0)
    # only steady holds; break the series between holds
    lt.append((float(r['t_s']), float(r['setpoint_rpm']) if hold else 0.0, float(r['actual_rpm'])))
hold_secs = sum(1 for x in lt if x[1] > 0) * 0.015

print('balls fed (beam clear with flywheel on):', len(balls), ['%.2f' % b for b in balls])
for drop_th in (200, 160, 130, 110, 100, 90, 80):
    for confirm in (1, 2):
        d = detect(main, drop_th, confirm)
        hits = sum(1 for b in balls if any(0 < x - b < 0.6 for x in d))
        extra = [x for x in d if not any(0 < x - b < 0.6 for b in balls)]
        fl = detect(lt, drop_th, confirm)
        print('drop>%3d confirm %d: balls caught %d/%d, other detections %d %s, false in %.0f s of no-ball holds: %d' % (
            drop_th, confirm, hits, len(balls), len(extra), ['%.2f' % x for x in extra][:5], hold_secs, len(fl)))
