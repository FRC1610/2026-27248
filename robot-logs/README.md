# Robot logs

Copies of the CSV logs from the Control Hub (`/sdcard/FIRST/data/`), kept so competition
matches and practice can be reviewed without connecting to the robot. One folder per event or
practice day.

To pull fresh logs over USB or Wi-Fi:

```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pull /sdcard/FIRST/data/ robot-logs\pulled
```

## Files

| File | Written by | Contents |
|---|---|---|
| `launch_events_fullauto_<stamp>.csv` | Full Auto | Auto mode, launches, turret states, Limelight (VISION), paths, failsafe |
| `shots_fullauto_<stamp>.csv` | Full Auto | One row per shot |
| `launch_events_primary_garden_<stamp>.csv`, `shots_primary_garden_<stamp>.csv` | Primary Garden Triple | Same as the two Full Auto files, plus the garden trip (GARDEN_ events) |
| `main_<stamp>.csv` | Main 2026 | One row per TeleOp loop (flywheel, uptake, heading, turret, pose, Limelight) |
| `launch_events_<stamp>.csv` | Main 2026 | TeleOp events (tracking toggles, launches, pinpoint faults) |
| `shots_<stamp>.csv` | Main 2026 | One row per TeleOp shot |
| `launcher_<stamp>.csv` | Launcher Tuning | One row per loop, with step-test phases; summarise with `python tools/flywheel_step_report.py <file>` |
| `heading_log_<date>.csv` | Both | That day's rows of the robot's `heading_log.csv`: auto start/end, handoff, Pinpoint dropouts |

`<stamp>` is `yyyyMMdd_HHmmss` on the Control Hub clock. A match is a `fullauto` file followed
by a `main` file about 40 s later.

## 2026-12-05 Powhatan Qualifier I

Event code `USCHSPOQ1`. Only the logs from our 10 matches are kept; pit tests and the one
auto + TeleOp run on the practice field (12:32) were removed. Match start times are the
event's actual start times (EST, from FTCScout); the robot's auto log starts about 30 s after.
Every match TeleOp ran the full ~2 minutes (112–121 s logged).

| Match | Start (EST) | Our alliance | Score (R–B) | Auto | TeleOp | Start / mode | Notes |
|---|---|---|---|---|---|---|---|
| Q5 | 11:23:49 | Red 2 | 63–19 | 112420 | 112459 | Red Scoring, Secondary | Never saw a target on pipeline 0; park timeout |
| Q13 | 12:14:50 | Blue 1 | 81–18 | — | — | — | No robot logs: Main 2026 was opened and closed within a second several times around 12:11–12:21 with the Pinpoint unreadable, and no auto ran |
| Q22 | 13:18:51 | Red 2 | 100–44 | 131922 | 132001 | Red Audience, Primary | Handed off (0, 0) |
| Q28 | 13:50:52 | Red 1 | 59–44 | 135123 | 135202 | Red Audience, Primary | Limelight sent nothing for the whole auto |
| Q43 | 15:10:49 | Blue 2 | 61–70 | 151119 | 151200 | Blue Scoring, Primary | Launches 2–3 REVERSE stuck in WAITING_FOR_TARGET; turret didn't reach REVERSE; handed off (0, 0) |
| Playoff M1 | 16:05:26 | Red 1 | 117–51 | 160556 | 160635 | Red Audience, Primary | Launch 1 took 8 s (3 intake unjams); launch 3 hit the 26 s failsafe |
| Playoff M3 | 16:21:45 | Blue 1 | 117–89 | 162215 | 162254 | Blue Scoring, Primary | Launch 3 2/4, intake jam; possession guard held |
| Playoff M5 | 16:37:17 | Red 1 | 111–56 | 163747 | 163826 | Red Audience, Primary | Park path timed out 16 in short; handed off (0, 0) |
| Playoff M8 | 16:58:08 | Blue 1 | 82–91 | 165837 | 165916 | Blue Scoring, Primary | Limelight sent nothing for the whole auto; launch 3 hit the failsafe |
| Playoff M9 | 17:16:32 | Blue 1 | 84–76 | 171702 | 171740 | Blue Scoring, Primary | Stalled after flower 1, stopped at 16.9 s with heading 44° off; handed off (0, 0) |

`heading_log_20261205.csv` is kept whole: it has the whole day's rows, pit tests included.

The (0, 0) handoff is fixed in commit 0fbd814.

## 2026-12-10 practice

One 20-minute Main 2026 run (`202541`), on code from before the odometry turret aim. The turret
didn't switch goals at midfield because that feature wasn't installed yet.

## 2026-12-17 practice

Eight Main 2026 runs, the first with odometry turret aim. Goal switching at midfield worked. The
Pinpoint heading drifted against the IMU, worst in `195659` and `202300` (177° in 5 min, standing
still). The slow-drift check in commit 3bcc1d2 came from these logs.

## 2026-12-23 practice

Main 2026 with added flywheel mass and the old gains (P 45 / F 22.5). `190928` is the run with
shots. `heading_log.csv` is the robot's whole file, not just that day.

## 2026-12-29 flywheel

Tuning for the added mass, 2500 RPM, no goal and no auto.

| File stamp | OpMode | What was tested |
|---|---|---|
| 151717 | Launcher Tuning | 10 step tests without balls: F 19 / 20 / 21 and P 45 / 50 / 55 / 60 |
| 152645 | Main 2026 | P 60 / F 20, ready tolerance 75 RPM: 0.68 s typical gap between balls |
| 153504 | Main 2026 | Ready tolerance 200 RPM, nudge delay 0.15 s (not kept): balls bunched up, and two launched together counted as one |
| 154400 | Main 2026 | Final settings, ready tolerance 200 RPM, nudge delay 0.25 s: 0.55 s typical gap, 24 of 24 shots counted |

## 2027-01-02 practice

Blue Scoring start, 2425 RPM in every auto. The other programmer's ballistic test logs are not
included. Commits are matched to runs by time, since the logs don't name the build.

| File stamp | OpMode | Shots | Notes |
|---|---|---|---|
| 101235–102754 | Main 2026 | 235 | Five runs; `102754` had 25 uptake unjams in 103 shots |
| 105001, 105122 | Full Auto (Primary) | 4, 12 | Before the aim and shot spacing fix (611fa12): 0.53 s typical gap, 0.35 s shortest. `105001` stopped early |
| 105235 | Main 2026 | 4 | Short run after auto |
| 110906 | Full Auto (Primary) | 12 | First run with the fix |
| 111106 | Full Auto (Primary) | 12 | Limelight sent nothing for the whole auto; every launch aimed from odometry after the 1.5 s timeout |
| 115045, 115134 | Primary Garden Triple | 4, 4 | Still on the old launch settings; stopped while waiting for the target |
| 115927 | Primary Garden Triple | 7 | Stopped during launch 2, after an intake jam |
| 120018 | Primary Garden Triple | 5 | Waited 10.0 s for the target; launch 2 fired 1, flower skipped |
| 120533 | Primary Garden Triple | 6 | First at half speed into the garden. Waited 6.5 s; launch 2 fired 2, flower skipped |
| 120940 | Primary Garden Triple | 8 | First after the intake stayed on for the drive back (b246b3a). Waited 3.6 s; intake jam; park timeout at the flower |
| 121102 | Primary Garden Triple | 12 | Waited 3.3 s; last shot at 25.5 s |
| 121252, 121400 | Primary Garden Triple | 4, 4 | Stopped during the garden trip |
| 121514 | Primary Garden Triple | 12 | Waited 2.1 s; last shot at 25.4 s |
| 121925 | Primary Garden Triple | 12 | No real wait; launch 3 done at 24.0 s |
| 122416 | Primary Garden Triple | 11 | Waited 1.9 s; intake jam in launch 3, park timeout before the last ball |
| 122455 | Main 2026 | 108 | Battery down to 8.3 V, 33 Pinpoint dropouts, 19 uptake unjams |

With the fix, the typical gap between shots was 0.70 s (shortest 0.52 s), and the turret was within
2° of the target before the first ball whenever the camera saw it. During the waits for the target
the camera was working but saw no tags; the cause isn't known.
