# Robot logs

Copies of the CSV logs from the Control Hub (`/sdcard/FIRST/data/`), kept so competition
matches can be reviewed without connecting to the robot. One folder per event.

To pull fresh logs over USB or Wi-Fi:

```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pull /sdcard/FIRST/data/ robot-logs\pulled
```

## Files

| File | Written by | Contents |
|---|---|---|
| `launch_events_fullauto_<stamp>.csv` | Full Auto | Auto mode, launches, turret states, Limelight (VISION), paths, failsafe |
| `shots_fullauto_<stamp>.csv` | Full Auto | One row per shot |
| `main_<stamp>.csv` | Main 2026 | One row per TeleOp loop (flywheel, uptake, heading, turret, pose, Limelight) |
| `launch_events_<stamp>.csv` | Main 2026 | TeleOp events (tracking toggles, launches, pinpoint faults) |
| `shots_<stamp>.csv` | Main 2026 | One row per TeleOp shot |
| `heading_log_<date>.csv` | Both | That day's rows of the robot's `heading_log.csv`: auto start/end, handoff, Pinpoint dropouts |

`<stamp>` is `yyyyMMdd_HHmmss` on the Control Hub clock. A match is a `fullauto` file followed
by a `main` file about 40 s later.

## 2026-12-05 Powhatan Qualifier I

Matches (auto → TeleOp). Runs not listed are pit and practice-field tests.

| Auto | TeleOp | Alliance / mode | Notes |
|---|---|---|---|
| 112420 | 112459 | Red Scoring, Secondary | Never saw a target on pipeline 0; park timeout |
| 123243 | 123321 | Blue Scoring, Primary | Launch 1 2/4 intake jam, retry confirmed empty; handed off (0, 0) |
| 131922 | 132001 | Red Audience, Primary | Handed off (0, 0) |
| 135123 | 135202 | Red Audience, Primary | Limelight sent nothing for the whole auto |
| 151119 | 151200 | Blue Scoring, Primary | Launches 2–3 REVERSE stuck in WAITING_FOR_TARGET; turret didn't reach REVERSE; handed off (0, 0) |
| 160556 | 160635 | Red Audience, Primary | Launch 1 took 8 s (3 intake unjams); launch 3 hit the 26 s failsafe |
| 162215 | 162254 | Blue Scoring, Primary | Launch 3 2/4, intake jam; possession guard held |
| 163747 | 163826 | Red Audience, Primary | Park path timed out 16 in short; handed off (0, 0) |
| 165837 | 165916 | Blue Scoring, Primary | Limelight sent nothing for the whole auto; launch 3 hit the failsafe |
| 171702 | 171740 | Blue Scoring, Primary | Stalled after flower 1, stopped at 16.9 s with heading 44° off; handed off (0, 0) |

The (0, 0) handoff is fixed in commit 0fbd814.
