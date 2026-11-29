# FTC Team 27248 — 2026 Robot Code

Robot code for FTC team 27248 (FRC1610 organization), 2026–27 season.

- **Built on:** FTC SDK 12.0, Android Studio and Java.
- **Robot:** a Control Hub plus an Expansion Hub.
- **Where the team's code lives:** `TeamCode/`.
- **Do not edit:** `FtcRobotController/`, the stock SDK app, unless upgrading the SDK.

For the FTC SDK itself (installing, deploying, release notes) see the
[FTC docs](https://ftc-docs.firstinspires.org/) and the
[FtcRobotController repo](https://github.com/FIRST-Tech-Challenge/FtcRobotController).

## Libraries

| Library | Version | Used for |
| --- | --- | --- |
| FTC SDK | 12.0.0 | Robot Controller app, hardware |
| [Pedro Pathing](https://pedropathing.com/) (`revhub`, `tuning`) | 3.0.2 / 1.0.3 | Autonomous path following |
| Pedro Ivy | 1.1.1 | Command scheduler for autonomous routines |
| [Panels](https://panels.bylazar.com/) (`fullpanels`) | 1.0.20 | Live telemetry, graphs, tunable values |

Panels runs on the robot at **http://192.168.43.1:8001** while connected to the robot's Wi-Fi.

## Building and deploying

```powershell
.\gradlew.bat :TeamCode:assembleDebug
```

Deploy from Android Studio (Run ▶ with the Control Hub connected over USB or Wi-Fi adb at
`192.168.43.1:5555`).

## Code layout (`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`)

| File / folder | What it is |
| --- | --- |
| `Constants.java` | All robot constants: speeds, RPMs, servo presets, pipelines, auto timing |
| `ShootTuning.java` | Flywheel PIDF, RPM and launch-sequence timings, editable live in Panels > Configurables |
| `RobotHardware.java` | Hardware map, drive, mechanisms, Pinpoint, IMU, Limelight, switches |
| `LaunchSequence.java` | Load / feed / shot-detect / unjam state machine shared by TeleOp and auto |
| `AutoLauncher.java` | Autonomous launch: turret swing, aim, LaunchSequence, empty confirmation |
| `TurretTracker.java`, `TurretDirection.java` | Limelight + heading turret aiming; FORWARD / REVERSE presets |
| `FlywheelVoltageComp.java` | Scales flywheel PIDF by battery voltage |
| `HeadingFusion.java`, `HeadingMonitor.java`, `HeadingLog.java` | Pinpoint heading with IMU backup, dropout logging |
| `AutoHandoff.java` | Passes heading, turret and wedge state from auto to TeleOp |
| `ShootLog.java` | Per-step and per-shot CSV logs |
| `RobotLights.java`, `Prism/` | goBILDA Prism LED status lights |
| `teleop/MainTeleOp.java` | **Main 2026** — competition TeleOp |
| `auto/FullAuto.java` | **Full Auto** — competition autonomous (PRIMARY / SECONDARY) |
| `auto/LaunchFourAuto.java` | **Launch 4 (no drive)** — launch the preloads only |
| `teleop/*Test.java`, `LauncherTuning`, `PrismLightSetup` | Bench / setup tools |
| `pedro/` | Pedro Pathing constants and tuning OpModes |

## Hardware map

Names must match the robot configuration on the Control Hub exactly.

| Name | Type | Purpose |
| --- | --- | --- |
| `leftFront`, `leftBack`, `rightFront`, `rightBack` | DcMotorEx | Mecanum drive (right side reversed) |
| `intakeLeft`, `intakeRight` | DcMotorEx | Intake rollers (left reversed) |
| `uptake` | DcMotorEx | Uptake (closed-loop RPM) |
| `flywheel` | DcMotorEx | Launcher flywheel (hub velocity PIDF, FLOAT) |
| `turret` | Servo (Axon, full-range PWM) | Turret aim |
| `flowerWedgeLeft`, `flowerWedgeRight` | Servo | Flower wedge (right reversed), UP / DOWN presets |
| `indexBeam1` | Digital | Beam break at the uptake (ball present) |
| `allianceToggle` | Digital | Alliance switch: LOW = Red, HIGH = Blue |
| `startPositionToggle` | Digital | Start switch: LOW = Audience, HIGH = Scoring |
| `pinpoint` | goBILDA Pinpoint (I2C, run at 100 kHz) | Odometry and heading |
| `imu` | Control Hub IMU | Heading backup |
| `limelight` | Limelight 3A | AprilTag aiming and target distance |
| `prism` | goBILDA Prism (I2C, optional) | Status lights |

## Driver controls — Main 2026

Drive is field-centric. Heading comes from the Pinpoint, with the IMU as backup. With no heading
at all the robot drives robot-centric.

### Gamepad 1 (driver)

| Control | Action |
| --- | --- |
| Left stick | Drive (translate) |
| Right stick X | Rotate |
| Left stick button | Toggle full / slow speed (0.85 / 0.5) |
| START | Heading reset: line up back to the wall, front facing the drivers' left, then press |

### Gamepad 2 (operator)

| Control | Action |
| --- | --- |
| A (hold) | Shoot: turns the flywheel on and feeds one ball at a time while held |
| B | Flywheel on / off (off also cancels A until released) |
| X | Turret tracking on / off (off = hold position) |
| Y | Flower wedge UP / DOWN |
| Right trigger / left trigger | Intake forward / reverse |
| Right stick X | Manual turret nudge while tracking |
| D-pad up / down | Flywheel RPM ± 25 |
| D-pad right / left | Uptake feed speed ± 5 % |
| Right bumper (hold) | Emergency: intake + uptake full forward |
| Left bumper (hold) | Emergency: intake + uptake full reverse |

### Lights (Prism)

| Lights | Meaning |
| --- | --- |
| Yellow snakes | Idle (no ball, flywheel off); also at power-on |
| Red / blue snakes | Alliance (INIT, or flywheel on with no ball) |
| Purple snakes | Ball loaded, flywheel not at speed |
| Green snakes | Ball loaded, flywheel at speed |
| Police lights | Shooting |

## Autonomous — Full Auto

Set the two switches before INIT. The Driver Station shows the alliance, starting side,
the routine that will run, the Limelight pipelines and the park timeout.

| Switches | Routine |
| --- | --- |
| Blue Scoring, Red Audience | **PRIMARY** — launch preloads, collect flower 1, launch, collect flower 2, launch, park right |
| Blue Audience, Red Scoring | **SECONDARY** — wait for a Limelight target (flywheel off), launch preloads, drive to park right |

**INIT controls (gamepad 1):**
- D-pad up / down: park timeout ± 1 s (default 26 s, range 5–29 s).
- D-pad left / right: park position. This is disabled (`AUTO_PARK_POSITION_SELECT_ENABLED`) until a park-left path exists, so the robot always parks right.

### Automations
- **Park timeout:** when it runs out, the auto stops whatever it's doing and drives straight to the park pose, unless it is already on its park path.
- **Possession guard:** a launch only counts as finished once the beam has seen no ball for 1 s after the last shot.
  - Launches that end STUCK or TIMEOUT are retried.
  - If the robot still isn't confirmed empty, the next collection steps are skipped, so it never holds more than 4 balls.
- **Last launch:** turns the flywheel off and returns the turret to the hold position.
- **Flower intake:** the flower intake paths end softly (slower, looser end conditions, with a 2 s cutoff), then the robot holds its position instead of pushing into the flower.
- **SECONDARY start:** adds a 180° heading offset, used through TeleOp too, so leave the switches as set.
- **Handoff to TeleOp:** heading, turret position and wedge UP/DOWN are passed to Main 2026 (valid for 120 s). Main 2026 is preselected after Full Auto.

## TeleOp automations
- **Launch sequence (hold A):**
  - stages a ball at the beam, waits for the flywheel to reach speed, and feeds;
  - detects each shot by the flywheel RPM dip;
  - reverses and re-pushes a stuck ball;
  - the first shot after spin-up waits until the flywheel is within 50 RPM of the setpoint.
- **Flywheel voltage compensation:** the PIDF gains are scaled by 11.7 V / filtered battery voltage. This can be switched off in Panels.
- **Uptake interlock:** the uptake can't feed forward unless the flywheel is on and up to speed (loading to the beam is allowed).
- **Turret tracking:** the turret aims using the Limelight tx, with heading-change assist. It returns to the hold position if the Limelight stops sending.
- **Heading backup:** the IMU takes over when the Pinpoint drops out, and the Pinpoint heading is corrected when it comes back.

## Tuning
- **Panels > Configurables:** `ShootTuning` (flywheel P/I/D/F, RPM, uptake speeds, launch timings). Changes take effect immediately; INIT telemetry warns when any value differs from its default.
- **Make changes permanent:** copy tuned values into the defaults in `ShootTuning.java` / `Constants.java`.
- **Pedro Pathing:** constants are in `pedro/Constants.java`; tuning OpModes are in `pedro/`.

## Logs on the robot

Logs are written to `/sdcard/FIRST/data/`. Pull them with
`adb connect 192.168.43.1:5555` then `adb pull /sdcard/FIRST/data/<file>`.

| File | Contents |
| --- | --- |
| `main_<time>.csv` | TeleOp, every loop: flywheel, uptake, beam, battery, heading source, loop time |
| `shoot_events_<time>.csv`, `shots_<time>.csv` | TeleOp launch-sequence steps and per-shot timing / RPM |
| `shoot_events_fullauto_<time>.csv`, `shots_fullauto_<time>.csv` | Full Auto launches, paths, possession guard, failsafe |
| `heading_log.csv` | Appended across OpModes: auto start/end, handoff, heading resets, Pinpoint dropouts |

## Backups in this repo

| Folder | Contents |
| --- | --- |
| [`limelight-pipelines/`](limelight-pipelines/) | Limelight 3A pipeline backups (`.vpr`): `RedScoring`, `RedAudience`, `BlueAudience`, `BlueScoring`, `AllRed`, `AllBlue`. Slot mapping and restore steps are in [its README](limelight-pipelines/README.md). |
| [`auto-paths/`](auto-paths/) | Pedro Pathing visualizer path files: `Primary-Auto-Path.pp.json` and `Secondary-Path.pp.json`. Open them in the [Pedro visualizer](https://visualizer.pedropathing.com/) to edit, then copy the poses into `FullAuto.java`. |

### Limelight pipeline slots

| Slot | Pipeline | Used by |
| --- | --- | --- |
| 0 | Red Scoring | Auto |
| 1 | Red Audience | Auto |
| 2 | Blue Audience | Auto |
| 3 | Blue Scoring | Auto |
| 8 | All Red tags | TeleOp (red) |
| 9 | All Blue tags | TeleOp (blue) |

Auto uses the start side's pipeline for FORWARD launches and the same alliance's other side
for REVERSE launches (e.g. Blue Scoring: 3, then 2).
