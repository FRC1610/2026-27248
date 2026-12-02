# Heavier flywheel: work in progress (2026-12-01)

Mass was added to the flywheel. This branch holds the tuning, code changes and logs from
that session. It was set aside before it was fully tested. Branch `261130` and PR #10 do **not**
include any of it. Revisit next week.

## Code on this branch (not on 261130)

| Change | Where | State |
|---|---|---|
| Flywheel step test (gamepad1 X in Launcher Tuning): spin-up, 300 RPM step down/up, coast | `testing/LauncherTuning.java` | Used for tests 1-5 below |
| Launcher Tuning applies the same battery-voltage gain scaling as Main 2026 | `testing/LauncherTuning.java` | Used |
| Step-test report script | `tools/flywheel_step_report.py` | Used |
| Flywheel gains P 45 -> 60, F 22.5 -> 19.0 (I 0.5, D 0 unchanged) | `Constants.FLYWHEEL_PIDF_*` | Tuned without balls; ball test only at 2500 RPM, no goal |
| Shot detection: drop 200 -> 100 RPM, re-arm 150 -> 75 RPM, only counts while a ball is past the beam | `Constants.SHOT_*`, `LaunchSequence` | 12/12 then 28/28 shots detected on the robot |
| Intake preload (bring the next ball up while one is in the uptake) | `LaunchSequence`, `MainTeleOp`, `LaunchTuning.PRELOAD_*` | **Did not work** (see below); left off (power 0) |
| A stuck-ball reverse that finds the uptake empty counts the ball as launched (`ASSUMED_SHOT`) and loads the next ball | `LaunchSequence`, `EMPTY_REVERSE_MEANS_LAUNCHED` | Simulated and replayed only, not run on the robot |
| Two-balls-in-uptake tracking (`TWO_IN_UPTAKE`), new log events | `LaunchSequence`, `LaunchLog` | Replayed only |

These changes only make sense with the heavier flywheel. With the old flywheel, keep the
committed values (P 45, F 22.5, SHOT_DROP_RPM 200, SHOT_REARM_RPM 150).

## Step tests (Launcher Tuning, no balls, 2500 RPM, ~12.9-13.1 V)

Logs: `logs/launcher_20261201_211518.csv` (test 1), `logs/launcher_20261201_211922.csv` (tests 2-5).
Summarise with `python tools/flywheel_step_report.py <file>`.

| Test | Gains | Steady at 2500 after spin-up | Steady at 2200 | Recovery from 2200: within 75 / 50 RPM | Recovery overshoot |
|---|---|---|---|---|---|
| 1 | P 45, F 22.5 | +139 | +62 | 0.24 / 0.36 s | +157 |
| 2 | P 45, F 20.0 | +48 | +12 | 0.34 / 0.45 s | (one high reading) |
| 3 | P 45, F 19.0 | +17 | -2 | 0.41 / 0.56 s | +71 |
| 4 | P 60, F 19.0 | +17 | +2 | 0.35 / 0.45 s | +29 |
| 5 | P 80, F 19.0 | +13 | -6 | 0.34 / 0.45 s | +71 |

- The encoder reads in ~43 RPM steps, so errors under ~20 RPM can't be resolved.
- Spin-up 0 -> within 50 RPM: ~1.7 s, at full motor power.
- Recovery is also at full motor power (~6.2 A at 2200-2300 RPM, the same as a full-power
  spin-up), so P above ~60 doesn't speed it up. Chosen: **P 60, I 0.5, D 0, F 19.0**.
- Coast-down from 2500 to half speed: ~0.80-0.88 s (no old-flywheel coast-down to compare).

## Ball tests in Main 2026 (no goal available)

Logs: `logs/main_*`, `logs/shots_*`, `logs/launch_events_*`.

- `20261201_212915`: with the new gains but the old 200 RPM shot threshold, only 2 of 8 shots
  were detected. Each missed shot ran false stuck-ball recovery and the next ball was never loaded.
- `20261201_213805`: 100 RPM threshold. 12/12 shots at uptake load 55% / feed 95%, then 16 more at
  70% / 100% (Panels test). Both 0.74 s median between shots. Faster uptake didn't help: the time
  goes to the intake bringing the next ball up (~0.28 s after the shot).

| | Old flywheel (11-30, 86 shots) | Heavier flywheel (12-01) |
|---|---|---|
| Speed drop per shot | 271 RPM | 186 RPM |
| Lowest RPM after a shot | 2229 | 2314 |
| Recovery | 0.26 s | 0.24 s |
| Contact speed | ~2571 (+67 over setpoint) | ~2529 (+29), spread +-25 |
| Time between shots | 0.74 s | 0.74 s |

- The ball seemed to launch with more force (driver's impression). The aim was set for the old
  contact speed, so the setpoint may need lowering once it can be tested at a goal.
- `20261201_215819`, `20261201_220159`: intake preload at power 1.0. While the uptake feeds, a ball
  reaching the beam is pulled straight in (TWO_IN_UPTAKE 23 times in 31 shots). The two dips merge
  (e.g. 2314 -> 2100 RPM with no recovery), the second shot isn't seen, and bursts stalled after
  2 balls. A timed preload won't fix it: the next ball takes 0.12-0.49 s to reach the beam and the
  shot comes 0.17-0.45 s after the beam clears.
- Uptake stuck-ball recoveries were frequent (10 in 28 shots in `213805`); worth a mechanical look.

## Still to do

1. Re-run the step test after any further flywheel changes; confirm P 60 / F 19.0.
2. Ball tests at a goal: is the contact speed right, or should the setpoint drop?
3. Confirm the shot detection changes over more bursts (and in the autos).
4. Try the `ASSUMED_SHOT` fallback on the robot.
5. Decide whether to keep or remove the preload code.

## Analysis helpers (`analysis/`)

- `shot_replay.py`: replays shot detection on a Main log with different thresholds.
- `ShotReplay.java`, `PreloadSim.java`: feed a Main log, or scripted scenarios, through the real
  `LaunchSequence`. Compile them with `Constants.java`, `launcher/LaunchSequence.java`,
  `launcher/LaunchTuning.java` and a stub `com.bylazar.configurables.annotations.Configurable`
  annotation.
