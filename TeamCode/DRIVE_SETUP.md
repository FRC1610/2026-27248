# Main 2026 TeleOp

Select **Main 2026** on the Driver Station. Gamepad 1 (driver) left stick controls
field-centric translation; right stick X controls rotation. Click the left stick
to toggle between full and half speed. If the odometry heading goes wrong, line the
robot up as at the match start (back against the wall, front facing the drivers' left)
and press **Start**:
the Pinpoint heading is zeroed and the start offset applies again, as at INIT (X/Y are
kept). Back/Share is not used.

Gamepad 2 (operator) runs the mechanisms:

| Control | Action |
| --- | --- |
| RT / LT | Intake forward / reverse (proportional). RT also runs the uptake until a ball reaches the beam |
| Hold A | **Launch**: feed one ball at a time; pressing A turns the flywheel on if it is off |
| D-pad right / left | Uptake feed speed +/-5% (default 70%; loading stays at 40%) |
| B | Flywheel on/off (off also cancels launch until A is released) |
| X | Turret tracking on/off |
| D-pad up / down | Flywheel setpoint +/-100 RPM |
| Y | Flower wedge up/down |
| Hold RB / LB | **Emergency**: intake and uptake full forward / reverse |
| Right stick X | Manual turret while tracking is on |

The flywheel and turret tracking only turn on from the buttons (a ball at the beam no longer
turns them on).

**Loading:** while the intake runs forward, the uptake runs slowly
(`UPTAKE_LOAD_SPEED_PERCENT`, 40%) until `indexBeam1` sees a ball, then stops with the ball
staged at the beam. The intake keeps following RT.

**Launch sequence (hold A, `LaunchSequence`):** wait until the flywheel is back within
`LAUNCH_READY_TOLERANCE_RPM` of its setpoint, feed the staged ball with the intake stopped
until the shot is detected (flywheel dip), then run the intake and uptake until the next ball
reaches the beam, and repeat. If the beam still sees the ball while feeding (it may not be
touching the uptake rollers yet), the intake pulses forward (`LAUNCH_NUDGE_DELAY_SEC` off,
`LAUNCH_NUDGE_PULSE_SEC` on, repeating) until the ball leaves the beam. If no shot follows
within `UPTAKE_STUCK_TIMEOUT_SEC`, the
uptake reverses until the ball is back at the beam, then pushes at 100% until it launches
(up to `UPTAKE_MAX_UNJAMS_PER_BALL` tries, then STUCK until A is released).

**Launch tuning (Panels > Configurables > `LaunchTuning`):** flywheel RPM and PIDF (applied
to the motor as soon as they change), uptake feed/load speed, intake power, shot
detection, ready tolerance, `FEED_DELAY_AFTER_READY_SEC`, `LOAD_DELAY_AFTER_SHOT_SEC`,
nudge timing and stuck-ball recovery. Defaults come from `Constants`; edits last until the
Robot Controller app restarts, and the Driver Station shows `!! Panels tuning active` while
any value differs from `Constants`. Copy good values into `Constants` to keep them.

Each run of Main 2026 writes, in `/sdcard/FIRST/data/`:
- `main_<time>.csv`: every loop.
- `launch_events_<time>.csv`: every launch-sequence step (burst start/end, state changes,
  beam blocked/clear, shot, flywheel ready, nudge, unjam, Panels value changes).
- `shots_<time>.csv`: one row per shot with wait, feed-to-beam-clear, beam-to-shot,
  interval, RPM at feed, lowest RPM, recovery time, time to load the next ball and the
  tuning values in use.

The turret auto-aims at the selected alliance pipeline's AprilTag target using the
turret-mounted Limelight (`tx`) plus Pinpoint heading changes (`TurretTracker`). When the
target passes the end of the turret's travel, the turret swings around to the other end.
While tracking is off the turret stays at `TURRET_HOLD_POSITION`; it starts off unless
`TURRET_TRACKING_ON_AT_START` is true. Measured turret positions (full-range PWM): 0.00 = 90 deg left
(counter-clockwise limit), 0.23 = forward toward the intake (start/hold), 0.45 = 90 deg right,
0.67 = rear, 0.87 = clockwise limit. Configure tag grouping or a priority tag ID in the Limelight web
interface; the code uses the pipeline's `tx`.

**Single Gamepad Test** (Test group) keeps the previous layout with every
control on gamepad 1.

Configure these exact hardware names on the Robot Controller:

| Name | Device / setting |
| --- | --- |
| `leftFront`, `leftBack` | Drive motors, forward direction |
| `rightFront`, `rightBack` | Drive motors, reversed direction |
| `pinpoint` | goBILDA Pinpoint odometry computer |
| `allianceToggle` | Digital input (Expansion Hub digital 0); low = red, high = blue |
| `startPositionToggle` | Digital input (Expansion Hub digital 1); low = Audience, high = Scoring (`START_POSITION_AUDIENCE_STATE`). Selects the Full Auto mode (PRIMARY / SECONDARY), the auto Limelight side pipelines and the SECONDARY 180° heading offset |
| `limelight` | Limelight 3A (Ethernet Device after a robot configuration scan) |

All drive motors use `RUN_USING_ENCODER` and brake at zero power.
Pinpoint uses goBILDA 4-bar pods, forward encoder FORWARD, strafe encoder REVERSED.
The forward pod sideways offset is **-3.375 inches**; the strafe pod forward
offset is **5.5625 inches**. These are passed to `setOffsets` in that order.

Initialization resets position and calibrates the Pinpoint IMU: keep the robot
stationary. On both alliances, start with the back of the robot against the wall and
its front facing the drivers' left: `BLUE_START_HEADING_OFFSET_RAD` and
`RED_START_HEADING_OFFSET_RAD` are both +90 degrees and are added to the Pinpoint
heading for field-centric driving.

Configuration and drive math were reviewed against `RobotHardware.java`,
`Competition.java`, `Testing/FieldCentricDriveTest.java`, and
`pedroPathing/PedroConstants.java` in FRC1610/2025-27248 at commit
`9e5de4d3e616af825a30111d2c6bedba205cbdc1`. The current FTC SDK's built-in
Pinpoint driver is used, with no additional libraries required.

Motor powers are normalized to [-1, 1], and all drive motors stop when the
OpMode exits.

**Heading backup (`HeadingFusion`).** Main 2026 keeps driving if the Pinpoint fails:

- Normally the Pinpoint heading is used. The Control Hub IMU (`imu`) is read every loop and
  kept aligned with it.
- If the Pinpoint stops reporting READY, a read fails, or its heading jumps more than
  `HEADING_JUMP_DEG` (15) from the IMU's (e.g. it rebooted), the IMU heading takes over with no
  jump. The Driver Station shows `!! Pinpoint lost - using IMU`. The code writes the correct
  heading back to the Pinpoint and uses it again once it agrees with the IMU for
  `PINPOINT_RETRUST_LOOPS` loops.
- With neither, the robot drives **robot-centric** (`!! NO HEADING - robot-centric`).
- Gamepad 1 Start still resets the heading, on the IMU alone if needed.
- IMU mounting: logo facing left, USB up, leaned back 15 deg (top tipped in, bottom tipped
  out to the left, so the logo face tilts upward; `CONTROL_HUB_LEAN_BACK_DEG`). **Check:** on a level robot, Panels "IMU pitch" and
  "IMU roll" should both read about 0, and "IMU yaw" should follow "Pinpoint heading" when
  the robot turns. If not, set `HEADING_IMU_BACKUP_ENABLED = false` until fixed.
Wiring, wheel directions, pod tracking, and
field-centric controls still require verification on the physical robot.

## goBILDA Prism status lights

The Prism RGB LED driver connects to an I2C port. In **Configure Robot**, add it on that
port's I2C bus as **goBILDA® Prism RGB LED Driver** named `prism`. The driver and
**Prism Configurator** come from goBILDA's
[FtcRobotController-Add-Prism](https://github.com/goBILDA-Official/FtcRobotController-Add-Prism/tree/Add-Prism/TeamCode/src/main/java/org/firstinspires/ftc/teamcode)
(`TeamCode/.../Prism/`, including `GoBildaPrismConfigurator.java`).

Run **Prism Light Setup** (Test group) once and press A: it sets the strip length to 48 LEDs,
saves these Artboards to the Prism and makes Artboard 0 play at power-on. They persist across
power cycles. Artboards 0-4 are snakes (speed 0.3, 4 LEDs apart) at 50% brightness;
Artboard 5 is police lights at 50% (`PRISM_LAUNCHING_BRIGHTNESS`). All cover LEDs 0-47.

| Artboard | Lights | When |
| --- | --- | --- |
| 0 | Yellow snakes | Power on (played by the Prism itself); during the match with no ball loaded and the flywheel off |
| 1 / 2 | Red / blue snakes | During INIT, from `allianceToggle`; during the match with no ball loaded and the flywheel running |
| 3 | Purple snakes | Ball at the uptake beam, flywheel off or not within 50 RPM of its setpoint |
| 4 | Green snakes | Ball at the uptake beam and flywheel within 50 RPM of its setpoint |
| 5 | Police lights | Main 2026 launch command running (GP2 A held, flywheel on); overrides 0-4 |

Main 2026 and Single Gamepad Test only switch Artboards when the state changes. Saving an
Artboard 0-5 with the Prism Configurator overwrites these; rerun Prism Light Setup to restore
them. Without a `prism` in the configuration, the lights code does nothing.

## Limelight 3A

Connect the camera's USB-C port to the Control Hub's blue USB 3.0 port using a
USB-C to USB-A cable. Scan in Driver Station **Configure Robot**, then name the
detected Ethernet Device `limelight` and save the configuration.

The code uses the existing FTC SDK Limelight driver, polls at 100 Hz, and starts
polling during initialization. Pipelines configured on the camera:

| Slot | Pipeline | Constant |
| --- | --- | --- |
| 0 | Red Scoring Side | `PIPELINE_RED_SCORING_SIDE` |
| 1 | Red Audience Side | `PIPELINE_RED_AUDIENCE_SIDE` |
| 2 | Blue Audience Side | `PIPELINE_BLUE_AUDIENCE_SIDE` |
| 3 | Blue Scoring Side | `PIPELINE_BLUE_SCORING_SIDE` |
| 8 | All Red tags (**red alliance default**) | `PIPELINE_ALL_RED_TAGS` |
| 9 | All Blue tags (**blue alliance default**) | `PIPELINE_ALL_BLUE_TAGS` |

`allianceToggle` (low = red, high = blue) selects pipeline **8** or **9**, at INIT and
whenever the toggle changes; requests are sent only when the selection changes.
The camera must already have these pipelines configured in its web interface.
Back up the pipeline files to `limelight-pipelines/` in this repository.

To configure the camera, connect it to a computer, open Limelight Hardware
Manager or `http://limelight.local:5801`, and set team number **27248**. Configure
the pipelines in the slots listed above. For AprilTag field-pose telemetry, load
the correct season's field map, enable **Full 3D**, and enter the measured camera
position and orientation relative to the robot. Mount measurements and target
settings must match the actual robot and field.

Main 2026 shows the **target distance** (inches) on the Driver Station: the floor
distance from the camera to the largest visible AprilTag, from the Limelight's 3D
solve (`RobotHardware.getTargetDistanceInches`). It reads "no target" without a
valid, fresh result; the pipeline's AprilTag size must be set correctly. Pipeline,
result age and tx/ty are in Panels only.

**Driver Station screens:** INIT shows the alliance and start position from the two
toggles. During the match it shows the flywheel (on/off, setpoint, actual RPM), target
distance and tracking on/off, plus `!!` alerts only when they apply (heading backup in
use, no heading, ball stuck, flywheel off while launching, emergency, log not recording). Everything
else is in Panels.
Limelight polling stops in the OpMode's termination cleanup, including an early
stop or initialization failure. Physical connectivity and detection have not
been verified on hardware.

References:
- [Limelight 3A quick-start](https://docs.limelightvision.io/docs/docs-limelight/getting-started/limelight-3a)
- [FTC programming guide](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming)
- [Last year's RobotHardware](https://github.com/FRC1610/2025-27248/blob/9e5de4d3e616af825a30111d2c6bedba205cbdc1/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotHardware.java)
