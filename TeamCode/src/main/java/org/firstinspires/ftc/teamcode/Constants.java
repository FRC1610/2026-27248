package org.firstinspires.ftc.teamcode;

/** Robot-wide tuning values and physical constants shared by OpModes and RobotHardware. */
public final class Constants {
    private Constants() {}

    // ---- Drive ----
    public static final double DRIVE_FULL_SPEED = 0.85;
    /** Speed scale used when the left-stick-click slow mode is active. */
    public static final double DRIVE_SLOW_SPEED = 0.5;
    /** Multiplier on strafe input to counter mecanum strafe losses. */
    public static final double STRAFE_CORRECTION = 1.1;
    /**
     * Seconds for a drive wheel's power to ramp from 0 to full (1.0), to limit current spikes
     * and brownouts. Slowing down/stopping is not ramped. Starting value; tune on the robot.
     */
    public static final double DRIVE_RAMP_UP_SECONDS = 0.4;

    // ---- Starting heading: robot front faces the drivers' LEFT at INIT (both alliances), ----
    // ---- with the back of the robot against the wall.                                    ----
    // Robot heading at INIT in the drivers' frame (CCW+, 0 = away from drivers), so left = +90.
    // Always added to the Pinpoint heading in Main 2026 (gamepad1 START re-zeroes the Pinpoint).
    public static final double BLUE_START_HEADING_OFFSET_RAD = Math.PI / 2.0;
    public static final double RED_START_HEADING_OFFSET_RAD = Math.PI / 2.0;

    // ---- Pinpoint odometry: forward pod's sideways offset and strafe pod's forward offset (in) ----
    public static final double FORWARD_POD_Y = -3.375;
    public static final double STRAFE_POD_X = 5.5625;

    // ---- Limelight pipelines (slots configured in the Limelight web interface) ----
    public static final int PIPELINE_RED_SCORING_SIDE = 0;
    public static final int PIPELINE_RED_AUDIENCE_SIDE = 1;
    public static final int PIPELINE_BLUE_AUDIENCE_SIDE = 2;
    public static final int PIPELINE_BLUE_SCORING_SIDE = 3;
    public static final int PIPELINE_ALL_RED_TAGS = 8;
    public static final int PIPELINE_ALL_BLUE_TAGS = 9;
    /** Default pipeline for each alliance, chosen from allianceToggle (low = red, high = blue). */
    public static final int RED_VISION_PIPELINE = PIPELINE_ALL_RED_TAGS;
    public static final int BLUE_VISION_PIPELINE = PIPELINE_ALL_BLUE_TAGS;
    public static final int LIMELIGHT_POLL_RATE_HZ = 100;
    /**
     * If the Limelight sends no new result for this long (ms), it is treated as disconnected and
     * turret tracking returns the turret to TURRET_HOLD_POSITION. Normal result age is well
     * under 100 ms. Starting value.
     */
    public static final double LIMELIGHT_LOST_TIMEOUT_MS = 500.0;

    // ---- Flywheel: goBILDA 5203 Yellow Jacket 6000 RPM (1:1), direct drive to the flywheel ----
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    /** Setpoint for Main 2026 and the autos. 2425 since 2027-01-02 (was 2500, then 2450). */
    public static final double FLYWHEEL_DEFAULT_RPM = 2425.0;
    public static final double FLYWHEEL_MAX_RPM = 6000.0;
    public static final double FLYWHEEL_RPM_STEP = 25.0;
    /**
     * Flywheel velocity PIDF gains (hub units) found with Launcher Tuning. Only applied when
     * FLYWHEEL_USE_TUNED_PIDF is true; otherwise the hub's default gains are used.
     */
    public static final boolean FLYWHEEL_USE_TUNED_PIDF = true;
    /*
     * Tuned 2026-11-22 with Launcher Tuning at 2575 RPM: F 22.5 holds speed (~12.6 V) with no
     * overshoot; P 30 recovers from a shot in ~0.22 s (P 10: ~0.8 s); I kept small (0.5) to trim
     * battery-voltage drift - I 3 caused +150 RPM overshoot after shots and +770 RPM at spin-up.
     * Confirmed 2026-11-29 in Main 2026 at 2500 RPM (~12 V, voltage comp on), 12+ shots each:
     * P 30 -> 35 cut the mean shot drop 293 -> 279 RPM (max 357 -> 314) and recovery
     * 0.16 -> 0.14 s. I 1.0 overshot +243 RPM at spin-up, which hid the first shot from
     * SHOT_DROP_RPM detection and triggered false stuck recovery, so I stays 0.5.
     * P 45 (2026-11-29, 20 shots): same ~348 RPM contact-to-bottom dip (the motor is near full
     * power during it, so gains can't shrink it), but contact RPM sd 30 -> 13 (18/20 at 2571)
     * and no creep from ball 1 to 4. Contact sits ~+67 RPM over setpoint; aim was set with it.
     * Also tried: I 0 / F 22.5 never reached setpoint (~2400); I 0 / F 25 centred it but sd 26
     * and 0.32 s recovery; I 0.25 / F 25 ran ~+85 RPM fast with sd 25.
     *
     * 2026-12-29, flywheel with the current added mass (coast 2500 -> half speed ~0.55 s; less
     * mass than on 2026-12-01, ~0.85 s). Launcher Tuning step test, no balls, 12.4-12.7 V, 10 runs:
     *   mean error at 2500 / 2200 RPM: F 19.0 -27 / -24, F 20.0 +16 / -5, F 21.0 +42 / +16
     *   (the encoder steps are ~43 RPM).
     *   P 45, 50, 55 and 60 (F 20.0) can't be told apart: back within 50 RPM after a 300 RPM
     *   step in 0.26-0.30 s, no more than 71 RPM overshoot.
     * With balls that day (Main 2026, 2500 RPM, ~12 V, 63 shots): mean contact +34 RPM over
     * setpoint, lowest 14 RPM under. Not checked at a goal or in an auto yet. The aim was set at
     * 2500 RPM with contact ~+67 RPM over setpoint (P 45 / F 22.5), so recheck it.
     */
    public static final double FLYWHEEL_PIDF_P = 60.0;
    public static final double FLYWHEEL_PIDF_I = 0.5;
    public static final double FLYWHEEL_PIDF_D = 0.0;
    public static final double FLYWHEEL_PIDF_F = 20.0;

    // ---- Flywheel battery-voltage compensation (FlywheelVoltageComp, RobotHardware) ----
    /**
     * true = the flywheel PIDF gains are multiplied by FLYWHEEL_NOMINAL_VOLTS / battery volts,
     * so the flywheel holds the same speed on fresh and used batteries (editable in Panels).
     */
    public static final boolean FLYWHEEL_VOLTAGE_COMP_ENABLED = true;
    /**
     * Battery voltage the PIDF gains above are correct for. 11.7 V: in the 2026-11-28 logs the
     * steady-state error with F 22.5 crossed zero between 11.5 and 12.0 V.
     */
    public static final double FLYWHEEL_NOMINAL_VOLTS = 11.7;
    /** Low-pass time constant (s) for the battery reading used for compensation. */
    public static final double FLYWHEEL_VOLTAGE_FILTER_SEC = 0.75;
    /** Battery is read at most this often (s); each read is a separate hub command. */
    public static final double FLYWHEEL_VOLTAGE_SAMPLE_SEC = 0.1;
    /** New compensated gains are sent to the hub at most this often (s)... */
    public static final double FLYWHEEL_PIDF_UPDATE_MIN_SEC = 0.25;
    /** ...and only when the gain multiplier changed by more than this (fraction). */
    public static final double FLYWHEEL_PIDF_MIN_SCALE_CHANGE = 0.01;
    /** Limits on the gain multiplier (0.85 = 13.8 V, 1.35 = 8.7 V at 11.7 V nominal). */
    public static final double FLYWHEEL_PIDF_SCALE_MIN = 0.85;
    public static final double FLYWHEEL_PIDF_SCALE_MAX = 1.35;

    // ---- Uptake (values from the original TestMode) ----
    public static final double UPTAKE_TICKS_PER_REV = 103.6;
    public static final double UPTAKE_MAX_RPM = 1620.0;
    /**
     * Feed speed (launching). 2026-11-27 launch tuning: 80 -> 90 roughly halved the 4-ball time;
     * 95 shaved a little more (feed to shot ~0.47 s).
     */
    public static final double UPTAKE_DEFAULT_SPEED_PERCENT = 95.0;
    /**
     * Loading speed (% of UPTAKE_MAX_RPM) while the intake brings a ball up to indexBeam1. Kept
     * low so the ball stops at the beam (the start of the uptake path) instead of coasting past.
     * Not changed by the d-pad. 55 (2026-11-27): 50 loaded in ~0.15-0.5 s; 60 once carried a
     * ball straight through the beam into the flywheel (back-to-back shot).
     */
    public static final double UPTAKE_LOAD_SPEED_PERCENT = 55.0;
    public static final double UPTAKE_SPEED_STEP_PERCENT = 5.0;
    /**
     * The uptake may only run forward while the flywheel is commanded on and measures at least
     * this speed. Reverse is always allowed.
     */
    public static final double UPTAKE_MIN_FLYWHEEL_RPM = 2000.0;

    // ---- Launch sequence and stuck-ball recovery in Main 2026 (LaunchSequence) ----
    /** false = Main 2026 never reverses/pushes a stuck ball automatically. */
    public static final boolean UPTAKE_STUCK_RECOVERY_ENABLED = true;
    /**
     * A shot is detected when the flywheel falls this far below max(setpoint, recent peak) (RPM).
     * Without added mass, dips were 230-400 RPM and 200 caught every shot. Added mass makes them
     * smaller: at 200, 2 of 8 shots were caught on 2026-12-01, and on 2026-12-23 (less mass) a
     * 186 RPM dip was missed and ran three false stuck-ball recoveries. 100 caught 28 of 28 on
     * 2026-12-01. SHOT_REARM_RPM is lowered with it so one dip can't count twice, and
     * SHOT_NEEDS_BALL_PAST_BEAM ignores the encoder noise it lets through.
     * 130 (2027-01-02): at 2425 RPM a 3-step encoder flicker (2314, 110 under) counted as a shot
     * in an auto, so the next ball was pulled in early and two left together. 130 needs a 4th
     * step, and still catches all 302 Main 2026 shots of 2026-12-29 and 2027-01-02 (max 1 loop
     * later).
     */
    public static final double SHOT_DROP_RPM = 130.0;
    /**
     * Shot drops are measured from max(setpoint, recent peak RPM), not just the setpoint, so a
     * shot taken while the flywheel is overspeed is still detected. The peak decays at this rate
     * (RPM/s): a ball pulls the flywheel down 250-350 RPM within ~0.05-0.1 s, far faster than
     * the PID ever brings it back down from an overshoot. 2026-11-29 replay of the Main log:
     * setpoint-only detection missed 4 shots fed at 2570-2700 RPM (each then ran false stuck
     * recovery); 200-800 RPM/s all caught them with no false shots.
     */
    public static final double SHOT_PEAK_DECAY_RPM_PER_SEC = 400.0;
    /**
     * Shot detection (re-)arms once the flywheel is back within this of its setpoint (RPM). Must
     * be below SHOT_DROP_RPM, and the feed can't start before re-arming, so this also caps
     * LAUNCH_FIRST_READY_TOLERANCE_RPM. A shot also needs the flywheel at least this far below its
     * setpoint: in the 2026-12-17 replay, one-loop spikes above it counted as shots otherwise.
     */
    public static final double SHOT_REARM_RPM = 75.0;
    /**
     * A shot only counts while a ball has passed indexBeam1 and not been launched yet (it is in
     * the uptake). With SHOT_DROP_RPM at 100 the encoder's ~43 RPM steps, or settling from an
     * overshoot, can look like a shot while holding speed. false = any drop counts.
     */
    public static final boolean SHOT_NEEDS_BALL_PAST_BEAM = true;
    /**
     * The next ball is fed once the flywheel is back within this far below its setpoint (RPM)
     * after a shot. 150 (2026-11-27, "feed early"): the ball takes ~0.45 s from feed start to
     * the flywheel, which finishes recovering meanwhile; at 50 the contact RPM was always within
     * -57/+71 of setpoint. Check contact_underspeed_rpm in shots_*.csv.
     * 75 (2026-11-29, P 35): at 150 the 2nd ball of each burst fed at 2357 RPM (143 under);
     * at 75 the lowest feed was 2443 (mean 2446 -> 2492) with the same ~1.13 s shot interval.
     * 200 (2026-12-29, P 60 / F 20, added mass), for speed: at 75 the uptake stopped at the beam
     * and restarted for most balls (0.68 s between shots; 0.50 s for one that never stopped).
     * The flywheel was within 200 RPM <= 0.17 s after a shot and within 75 by 0.27 s, and the next
     * ball can't reach it before ~0.45 s. Run that day: contact stayed within
     * 14 RPM below setpoint. If contact_underspeed_rpm in shots_*.csv
     * grows (e.g. on a low battery), lower this.
     * 75 again (2027-01-02): at 200 the balls left too close together in auto (0.35-0.55 s) and
     * were released ~150 RPM slow on average. Expect ~0.68 s between shots.
     */
    public static final double LAUNCH_READY_TOLERANCE_RPM = 75.0;
    /**
     * The first ball after the flywheel starts (no shot yet, e.g. a spin-up from rest) is fed
     * only once the flywheel is within this far below its setpoint (RPM). Feeding at
     * LAUNCH_READY_TOLERANCE_RPM during a spin-up hit at 2443 RPM (57 under) on 2026-11-28: the
     * flywheel was still accelerating, not recovering.
     */
    public static final double LAUNCH_FIRST_READY_TOLERANCE_RPM = 50.0;
    /** Intake power while the launch sequence loads the next ball. */
    public static final double LAUNCH_INTAKE_POWER = 1.0;
    /**
     * Pre-stage: when launch starts with a ball already past the beam (coasted into the uptake
     * while loading), first reverse it back to the beam (UPTAKE_UNJAM_POWER, at most
     * UPTAKE_STUCK_REVERSE_MAX_SEC), then feed it normally. A ball starting from rest inside the
     * uptake jammed in ~half of all bursts (2026-11-27); a running start from the beam works.
     */
    public static final boolean LAUNCH_PRESTAGE_PENDING_BALL = true;
    /**
     * Intake nudge: a ball can block indexBeam1 without touching the uptake rollers yet. While
     * feeding (or pushing) with the ball still in the beam, after LAUNCH_NUDGE_DELAY_SEC the intake
     * runs at LAUNCH_NUDGE_INTAKE_POWER for LAUNCH_NUDGE_PULSE_SEC to push it onto the rollers;
     * repeated (delay, pulse, delay, ...) until the ball leaves the beam.
     * Keep the delay at 0.25: at 0.15 (2026-12-29) nearly every ball was nudged, which also pushed
     * the next ball up early. It then stopped in or at the uptake (up to 1.5 s between shots), and
     * once two balls launched ~0.1 s apart and counted as one.
     */
    public static final double LAUNCH_NUDGE_DELAY_SEC = 0.25;
    public static final double LAUNCH_NUDGE_PULSE_SEC = 0.15;
    public static final double LAUNCH_NUDGE_INTAKE_POWER = 1.0;
    /**
     * Stuck ball: uptake fed forward this long (s) with no shot (timed from the start of feeding,
     * and again from the ball passing the beam). 2026-11-30: beam-to-shot took 0.21 s typically,
     * 0.48 s at the 99th percentile; at 0.5 s, 7 of 34 unjams fired just before the shot
     * (beam-to-shot 0.58-0.62 s). 0.7 s skips those and delays a real jam-clear by 0.2 s.
     */
    public static final double UPTAKE_STUCK_TIMEOUT_SEC = 0.7;
    /** Stuck ball: uptake power (negative = reverse) used to back the ball up to the beam. */
    public static final double UPTAKE_UNJAM_POWER = -1.0;
    /** Longest reverse (s) while waiting for the stuck ball to reach the beam. */
    public static final double UPTAKE_STUCK_REVERSE_MAX_SEC = 1.0;
    /** Stuck ball: uptake power used to push the ball through after reversing (100%). */
    public static final double UPTAKE_STUCK_PUSH_POWER = 1.0;
    /**
     * Longest push (s) with no shot before reversing and pushing again. Pushes that work launch
     * within 0.4-0.6 s (2026-11-27); 1.5 wasted ~0.7 s per failed push.
     */
    public static final double UPTAKE_STUCK_PUSH_MAX_SEC = 0.8;
    /**
     * Reverse-and-push attempts allowed on one ball before Main 2026 stops the uptake and shows
     * "STUCK" (instead of looping). Cleared by a shot or releasing launch (gamepad2 A).
     */
    public static final int UPTAKE_MAX_UNJAMS_PER_BALL = 3;

    // ---- Intake jam-clear (ball stuck before indexBeam1 while launching; LaunchSequence) ----
    /** Balls the robot holds when full. While a burst has fewer shots, a ball is expected. */
    public static final int LAUNCH_BALL_CAPACITY = 4;
    /** false = the intake never reverses on its own while loading during a launch. */
    public static final boolean INTAKE_UNJAM_ENABLED = true;
    /**
     * Loading with no ball reaching the beam for this long (s) = intake jam. Normal loads take
     * ~0.23 s (90% within 0.77 s, 2026-11-29); jams sat 2.4-3.9 s at full forward power and
     * only cleared when the driver released and re-pressed launch.
     */
    public static final double INTAKE_JAM_TIMEOUT_SEC = 1.0;
    /**
     * Intake power (negative = reverse) and duration (s) of each jam-clear pulse. 2026-11-29:
     * -1.0 for 0.25 s freed 2 of 5 jams but pushed the ball back out of the intake twice;
     * -0.4 for 0.15 s freed 4 of 4 (ball at the beam 0.37-0.48 s later), none ejected.
     */
    public static final double INTAKE_UNJAM_POWER = -0.4;
    public static final double INTAKE_UNJAM_REVERSE_SEC = 0.15;
    /**
     * Stronger pulse used from the 2nd jam-clear pulse on the same ball. 2026-11-30: the first
     * gentle pulse freed 12 of 20 jams, but repeating it freed only 2 of 9. Kept short of the
     * -1.0 / 0.25 s that pushed balls out of the intake (2026-11-29). Starting value; tune.
     */
    public static final double INTAKE_UNJAM_STRONG_POWER = -0.6;
    public static final double INTAKE_UNJAM_STRONG_REVERSE_SEC = 0.2;
    /** Jam-clear pulses per ball; after that loading just keeps running forward. */
    public static final int MAX_INTAKE_UNJAMS_PER_BALL = 3;

    // ---- Autonomous launch (AutoLauncher) ----
    /**
     * Out of balls: if the launch sequence has been loading (intake + uptake running) this long
     * (s) without indexBeam1 seeing the next ball, the launch ends early (OUT_OF_BALLS). Must
     * cover the slowest intake-to-beam trip plus all MAX_INTAKE_UNJAMS_PER_BALL jam-clear
     * pulses: pulses start at ~1.0, ~2.15 and ~3.35 s, and a freed ball reached the beam
     * 0.33-0.8 s after its pulse started (2026-11-30). At 2.5 s only 2 pulses fitted, and 3
     * launches ended with balls still inside. If a pulse fired during the wait, the robot is NOT
     * counted as empty.
     */
    public static final double AUTO_NO_BALL_TIMEOUT_SEC = 4.2;
    /**
     * Longest wait (s) for the turret to lock on the target (after swinging to the launch's start
     * direction) before launching anyway from where it points.
     */
    public static final double AUTO_AIM_TIMEOUT_SEC = 1.5;
    /**
     * An auto launch counts as aimed (and may feed) once the Limelight error is within this many
     * degrees on AUTO_AIM_FRAMES new frames in a row. Seeing the target used to be enough:
     * on 2027-01-02 the first balls of two launches left with the turret 4-12 deg off.
     */
    public static final double AUTO_AIM_TOLERANCE_DEG = 2.0;
    public static final int AUTO_AIM_FRAMES = 2;
    /**
     * Possession safety: after the requested number of shots is detected, the launch keeps
     * loading (intake + uptake) and only finishes once the beam has seen no further ball for this
     * long (s); any ball that does turn up is launched too. Guards against a miscounted shot
     * (a false flywheel dip) leaving a ball in the robot before the next collection. Normal
     * intake-to-beam loads take 0.15-0.5 s.
     */
    public static final double AUTO_EMPTY_CONFIRM_SEC = 1.0;
    /**
     * Once the requested shots are counted, the empty check may run past the launch timeout by
     * up to AUTO_EMPTY_CONFIRM_SEC + this (s), so a late last shot still gets a full check
     * instead of ending TIMEOUT (not confirmed empty). Loop time margin.
     */
    public static final double AUTO_EMPTY_CONFIRM_GRACE_SEC = 0.25;
    /**
     * Auto: longest gap (s) between VISION log rows (what the Limelight returned, VisionLog)
     * while nothing changes; a change in valid / pipeline / target-visible is logged at once.
     */
    public static final double AUTO_VISION_LOG_INTERVAL_SEC = 0.1;
    /**
     * FullAuto IMU backup: the IMU-based heading is written back into Pedro's pose only when it
     * differs from Pedro's (Pinpoint) heading by at least this much (deg), i.e. a Pinpoint reset,
     * not IMU lag during a fast turn. Smaller disagreements still switch the turret assist and
     * the TeleOp handoff to the IMU-based heading.
     */
    public static final double AUTO_HEADING_REALIGN_MIN_DEG = 45.0;
    /**
     * FullAuto INIT warning: the IMU (zeroed at INIT) has turned more than this (deg), so the
     * robot was moved after INIT, while the Pinpoint's own IMU was calibrating.
     */
    public static final double AUTO_INIT_TURNED_WARN_DEG = 2.0;
    /** Extra launch attempts (FullAuto) when a launch ends without confirming the robot empty. */
    public static final int AUTO_LAUNCH_EMPTY_RETRIES = 1;
    /** Time limit (s) for each extra launch attempt. */
    public static final double AUTO_LAUNCH_RETRY_TIMEOUT_SEC = 5.0;
    /**
     * Park timeout (s into auto, FullAuto): at this time the routine is abandoned (any launch
     * stopped) and the robot drives to the park pose. Default; adjustable during INIT with
     * gamepad1 d-pad up/down in AUTO_PARK_TIMEOUT_STEP_SEC steps, within MIN..MAX.
     */
    public static final double AUTO_PARK_TIMEOUT_DEFAULT_SEC = 26.0;
    public static final double AUTO_PARK_TIMEOUT_STEP_SEC = 1.0;
    public static final double AUTO_PARK_TIMEOUT_MIN_SEC = 5.0;
    public static final double AUTO_PARK_TIMEOUT_MAX_SEC = 29.0;
    /**
     * Park position choice during INIT (gamepad1 d-pad left/right): RIGHT (132, 20) or LEFT
     * (132, 51), blue coordinates (see FullAuto.buildPoses). While false, the robot always parks
     * RIGHT.
     */
    public static final boolean AUTO_PARK_POSITION_SELECT_ENABLED = true;
    /**
     * SECONDARY, for working around alliance partners (set during INIT on gamepad2):
     * wait before park (d-pad up/down, AUTO_PARK_WAIT_STEP_SEC steps, 0..AUTO_PARK_WAIT_MAX_SEC):
     * the robot holds where it is this long before starting its park path. The park timeout
     * still applies and cuts the wait short.
     */
    public static final double AUTO_PARK_WAIT_DEFAULT_SEC = 0.0;
    public static final double AUTO_PARK_WAIT_STEP_SEC = 1.0;
    public static final double AUTO_PARK_WAIT_MAX_SEC = 25.0;
    /**
     * SECONDARY skip flower (gamepad2 Y toggles during INIT): after launching the preloads, drive
     * pull forward -> flower 2 staging -> park, without collecting flower 2 or a second launch.
     */
    public static final boolean AUTO_SKIP_FLOWER_DEFAULT = false;

    /**
     * FullAuto PRIMARY hive check at flower 1 staging, after collecting: the robot holds still
     * for up to AUTO_HIVE_CHECK_SEC while the Limelight looks at goal 1 on the start-side
     * pipeline. A valid result with at least AUTO_HIVE_CHECK_MIN_TAGS tags means goal 1 is still
     * in its original position (not tipped up): the robot drives back to the start, launches
     * the flower 1 balls at goal 1 and parks, skipping flower 2. Otherwise it goes on to flower 2
     * as usual. Off until the Limelight can reliably see both tags from flower 1 staging.
     */
    public static final boolean AUTO_HIVE_CHECK_ENABLED = false;
    public static final double AUTO_HIVE_CHECK_SEC = 3.0;
    /**
     * Tags needed in one result to count goal 1 as in its original position. 2 matches a
     * pipeline set to be valid only with two tags; 1 leaves the decision to the pipeline alone.
     */
    public static final int AUTO_HIVE_CHECK_MIN_TAGS = 2;
    /** Outtake (reverse intake and uptake). Not used yet. */
    public static final double AUTO_OUTTAKE_SEC = 1.5;
    public static final double AUTO_OUTTAKE_INTAKE_POWER = -1.0;
    public static final double AUTO_OUTTAKE_UPTAKE_POWER = -1.0;


    // ---- Uptake beam sensor (indexBeam1) ----
    /**
     * indexBeam1 reading (DigitalChannel.getState()) that means a ball is blocking the beam:
     * false (LOW). Verified on the robot (2026-11-22).
     */
    public static final boolean INDEX_BEAM_BALL_STATE = false;

    // ---- goBILDA Prism LED driver (I2C, configured as "prism") ----
    /**
     * Artboards saved on the Prism by Prism Light Setup (run once). Artboard 0 is the power-on
     * default; the TeleOps only switch between these.
     */
    public static final int PRISM_ARTBOARD_POWER_ON = 0;      // yellow snakes (power on / idle)
    public static final int PRISM_ARTBOARD_RED = 1;           // red snakes (red alliance)
    public static final int PRISM_ARTBOARD_BLUE = 2;          // blue snakes (blue alliance)
    public static final int PRISM_ARTBOARD_BALL_SPINUP = 3;   // purple snakes
    public static final int PRISM_ARTBOARD_BALL_READY = 4;    // green snakes
    public static final int PRISM_ARTBOARD_LAUNCHING = 5;      // police lights (launch command)
    public static final int PRISM_ARTBOARD_BALL_READY_NOT_AIMED = 6; // green pulse
    /**
     * LEDs in the chain (indexes 0 to PRISM_LED_COUNT - 1), in segments of 6 + 6 + 12 + 6 + 6 +
     * 12. Every base Artboard covers all of them.
     */
    public static final int PRISM_LED_COUNT = 48;
    /** The two 12-LED segments (first and last LED, inclusive) that show warnings. */
    public static final int[][] PRISM_WARNING_SEGMENTS = {{12, 23}, {36, 47}};
    /** Warning Blink brightness (0-100). */
    public static final int PRISM_WARNING_BRIGHTNESS = 75;
    /** Warning Blink period (ms); each color shows for half of it. */
    public static final int PRISM_WARNING_BLINK_PERIOD_MS = 500;
    /** Green pulse period (ms) for "ball ready, turret not aimed". */
    public static final int PRISM_NOT_AIMED_PULSE_PERIOD_MS = 1000;
    /** LED brightness (0-100) for the snake artboards. */
    public static final int PRISM_BRIGHTNESS = 50;
    /** LED brightness (0-100) for the police lights shown while the launch command runs. */
    public static final int PRISM_LAUNCHING_BRIGHTNESS = 50;
    /**
     * Police lights style for the launching Artboard: 1, 2 or 3 (the Prism's three emergency
     * vehicle styles; 1 is the Prism default). Preview them in Prism Light Setup, then re-save.
     */
    public static final int PRISM_LAUNCHING_POLICE_STYLE = 1;
    /** Snake speed (0-1) for all artboards. */
    public static final float PRISM_SNAKE_SPEED = 0.3f;
    /** LEDs between consecutive snakes on all artboards. */
    public static final int PRISM_SNAKE_SPACING = 4;
    /** Flywheel counts as "at speed" (green) within this many RPM of its setpoint. */
    public static final double LIGHTS_FLYWHEEL_READY_TOLERANCE_RPM = 50.0;
    /**
     * Turret counts as aimed (green snakes rather than green pulse) when the aim error (Limelight
     * error plus launch-on-the-move lead) is within this many degrees. Starting value; tune.
     */
    public static final double LIGHTS_AIM_TOLERANCE_DEG = 3.0;
    /** TeleOp length (s), for the endgame warning. */
    public static final double TELEOP_DURATION_SEC = 120.0;
    /** Endgame warning (pink) for the last this many seconds of TeleOp. */
    public static final double LIGHTS_ENDGAME_WARNING_SEC = 10.0;

    // ---- Heading backup: Control Hub IMU ("imu") when the Pinpoint fails (HeadingFusion) ----
    /**
     * Control Hub mounting: logo facing the robot's LEFT, USB ports UP, then leaned back this many
     * degrees: top (USB) tipped in toward the robot's center, bottom tipped out to the left, so
     * the logo face tilts upward (rotation about the robot's forward axis).
     * Check: on a level robot, Panels "IMU pitch/roll" should both read about 0.
     */
    public static final double CONTROL_HUB_LEAN_BACK_DEG = 15.0;
    /**
     * false = ignore the IMU: Pinpoint only, and robot-centric driving if it fails. Use this if
     * the IMU heading turns out wrong (e.g. mounting not as described above).
     */
    public static final boolean HEADING_IMU_BACKUP_ENABLED = true;
    /** Pinpoint heading more than this far (deg) from the IMU's = Pinpoint reset or glitch. */
    public static final double HEADING_JUMP_DEG = 15.0;
    /** A distrusted Pinpoint must agree with the IMU within this (deg)... */
    public static final double HEADING_AGREE_DEG = 3.0;
    /** ...for this many loops in a row before it is used again. */
    public static final int PINPOINT_RETRUST_LOOPS = 25;
    /**
     * Heading writes to a distrusted Pinpoint before giving up on writing (HeadingFusion): then a
     * Pinpoint within HEADING_JUMP_DEG of the IMU-based heading is used as it is. 2026-11-30: one
     * TeleOp wrote it ~820 times, each reading back ~3 deg off, and never trusted it again.
     */
    public static final int HEADING_REALIGN_MAX_WRITES = 3;
    /**
     * Slow Pinpoint heading drift (HeadingFusion): over this window (s), Pinpoint-minus-IMU may
     * change by at most HEADING_DRIFT_MAX_DEG_PER_SEC (counted only while the robot turns slower
     * than HEADING_DRIFT_MAX_TURN_DEG_PER_SEC); faster, and the Pinpoint is realigned to the IMU.
     * Replayed on the logs: the 2026-12-05 matches peak at 0.29 deg/s (never trips); the
     * 2026-12-17 drifting runs at 0.42-0.82 deg/s (trips every window).
     */
    public static final double HEADING_DRIFT_WINDOW_SEC = 10.0;
    public static final double HEADING_DRIFT_MAX_DEG_PER_SEC = 0.3;
    public static final double HEADING_DRIFT_MAX_TURN_DEG_PER_SEC = 30.0;

    // ---- Full Auto: driving into a flower (FullAuto.followIntoFlower / flowerIntakeModifiers) ----
    /**
     * Pedro path overrides for the two flower intake paths, so the robot doesn't push forever
     * when the flower / wall stops it short of the end pose (defaults in brackets):
     * parametric T: the path counts as at its end from 1 - this along it [0.025 = 97.5%].
     */
    public static final double FLOWER_INTAKE_PARAMETRIC_T = 0.15;
    /** Then completes after this long correcting at the end (ms) [100]... */
    public static final double FLOWER_INTAKE_END_TIMEOUT_MS = 250.0;
    /** ...or once within this distance of the end pose (in) [0.1]. */
    public static final double FLOWER_INTAKE_TRANSLATIONAL_IN = 1.5;
    /** Approach speed, fraction of the max achievable speed (slower into the flower). */
    public static final double FLOWER_INTAKE_MAX_PATH_SPEED = 0.5;
    /** Braking aggression at the end [1.0]; lower = gentler stop. */
    public static final double FLOWER_INTAKE_BRAKE_AGGRESSION = 0.8;
    /**
     * Safety net: the flower intake follow is ended after this long (ms) even if Pedro never
     * declares the path complete; the robot then holds where it is.
     */
    public static final double FLOWER_INTAKE_FOLLOW_TIMEOUT_MS = 2000.0;

    // ---- Full Auto: park paths (FullAuto.followToPark) ----
    /**
     * Park path safety net: the follow is ended after this long (ms) even if Pedro hasn't
     * finished (e.g. a partner robot is in the way), and the robot holds where it is. For the
     * park paths from flower 2 and from SECONDARY's pull-forward spot (~40-55 in). 2026-11-30:
     * the failsafe drove from flower 2 to the right park in under 4 s, turning 180 deg on the way.
     */
    public static final double AUTO_PARK_FOLLOW_TIMEOUT_MS = 5000.0;
    /** The same for the hive-check park, from the PRIMARY start (~115 in). */
    public static final double AUTO_PARK_FROM_START_FOLLOW_TIMEOUT_MS = 8000.0;

    // ---- Pinpoint I2C ----
    /**
     * true = run the Pinpoint's I2C bus at STANDARD_100K instead of the driver's FAST_400K. At
     * 400 kHz the Pinpoint returned corrupted data (FAULT_BAD_READ) about every 1-4 s on two
     * different ports (2026-11-28). Set false to go back to 400 kHz.
     */
    public static final boolean PINPOINT_I2C_STANDARD_SPEED = true;

    // ---- Autonomous -> TeleOp handoff (AutoHandoff) ----
    /**
     * Main 2026 uses the Pinpoint heading, turret and flower wedge positions left by autonomous
     * only if autonomous ended at most this long ago (s). Normal match transition: ~8 s plus
     * the time to press INIT.
     */
    public static final double AUTO_HANDOFF_MAX_AGE_SEC = 120.0;

    // ---- Start position toggle (startPositionToggle digital input) ----
    /**
     * startPositionToggle reading (getState()) that means the Audience start: false (LOW);
     * HIGH = Scoring. (Reversed 2026-11-28; was HIGH = Audience.)
     */
    public static final boolean START_POSITION_AUDIENCE_STATE = false;

    // ---- Driver controls ----
    public static final double TRIGGER_DEADBAND = 0.05;

    // ---- Turret: Axon MAX (programmed 355 deg) -> 1:3.2 overdrive kit -> 2.75:1 turret ----
    public static final double TURRET_SERVO_RANGE_DEG = 355.0;
    public static final double TURRET_OVERDRIVE_RATIO = 3.2;
    public static final double TURRET_REDUCTION_RATIO = 2.75;

    /**
     * Target out of view this long (s) counts as lost: the turret search stick (GP2 left stick X)
     * works again. Short dropouts (a ball or robot passing in front) keep it locked out.
     */
    public static final double TURRET_TARGET_LOST_TIMEOUT_SEC = 1.0;

    /** How long in seconds it takes for the manual turret to forget where the last april tag was */
    public static final double TURRET_MANUAL_LOST_TIMEOUT_SEC = 3.0;

    /** Turret degrees per 1.0 of servo position from the specs above (~413); reference only. */
    public static final double TURRET_SPEC_DEG_PER_SERVO_UNIT =
            TURRET_SERVO_RANGE_DEG * TURRET_OVERDRIVE_RATIO / TURRET_REDUCTION_RATIO;
    /**
     * Measured turret degrees per 1.0 of servo position (~403), with the full-range PWM below:
     * 0.00 = 90 deg left, 0.23 = forward, 0.45 = 90 deg right, 0.67 = 180 deg (rear), so
     * 270 deg over 0.67. All four points fit within ~3 deg (less than one 0.01 step).
     */
    public static final double TURRET_DEG_PER_SERVO_UNIT = 270.0 / 0.67;
    /**
     * Turret PWM pulse range (microseconds), applied in code. Same as the SDK's built-in
     * "Full Range Servo" type (500-2500); a plain "Servo" defaults to 600-2400, which would
     * only give ~90% of the Axon's programmed travel.
     */
    public static final double TURRET_PWM_MIN_US = 500.0;
    public static final double TURRET_PWM_MAX_US = 2500.0;
    /**
     * Safe turret servo limits; every turret command is clipped to this range. Measured:
     * 0.00 = counter-clockwise limit, 90 deg left of forward;
     * 0.87 = clockwise limit, ~258 deg right of forward (past the rear).
     * About 350 deg of travel in total, so there is a ~10 deg gap the turret can't reach,
     * just behind 90 deg left; TurretTracker wraps around it.
     */
    public static final double TURRET_MIN_POSITION = 0.00;
    public static final double TURRET_MAX_POSITION = 0.87;
    /** Turret Limit Test step per d-pad press (0.01 x ~403 deg/unit = ~4.0 deg of turret). */
    public static final double TURRET_LIMIT_TEST_STEP = 0.01;

    // ---- Turret tracking (TurretTracker). Angles are robot-relative, CCW-positive (deg). ----
    /**
     * Whether Main 2026 starts with turret tracking on. Gamepad2 X toggles tracking during the
     * match, and a ball newly reaching the uptake beam turns it on. While off, the turret holds
     * TURRET_HOLD_POSITION (no Limelight tracking, no manual stick).
     */
    public static final boolean TURRET_TRACKING_ON_AT_START = false;
    /** Servo position where the turret points straight forward, toward the intake (measured). */
    public static final double TURRET_FORWARD_POSITION = 0.23;
    /**
     * +1 if increasing servo position turns the turret counter-clockwise (left, seen from
     * above), -1 if clockwise. Measured: 0.00 is 90 deg left, 0.45 is 90 deg right, so
     * increasing = clockwise.
     */
    public static final int TURRET_DIRECTION_SIGN = -1;
    /**
     * +1 if Limelight tx is positive when the target is to the RIGHT of the crosshair, -1 if
     * left. Team spec: tx > 0 = turret too far left (turn clockwise/right), tx < 0 = turret too
     * far right (turn counter-clockwise/left), which is +1.
     */
    public static final int TURRET_TX_SIGN = 1;
    /**
     * Fraction of the Limelight error corrected per correction. Corrections are made only on a
     * new Limelight frame taken after the turret has settled from the previous one, so each
     * tx is used once. Slightly below 1 to avoid overshoot. Starting value; tune.
     */
    public static final double TURRET_VISION_GAIN = 0.8;
    /**
     * Extra wait (s) after a correction's estimated servo travel time before trusting the
     * Limelight again: covers camera capture/processing latency and servo settling.
     */
    public static final double TURRET_VISION_SETTLE_SEC = 0.15;
    /** Ignore Limelight errors smaller than this (deg) to stop jitter. */
    public static final double TURRET_TX_DEADBAND_DEG = 0.5;
    /** Ignore Limelight results older than this (ms). */
    public static final double TURRET_MAX_VISION_AGE_MS = 100.0;
    /** Manual turret (GP2 left stick X) speed at full stick (deg/s). */
    public static final double TURRET_MANUAL_RATE_DEG_PER_SEC = 120.0;
    public static final double TURRET_MANUAL_DEADBAND = 0.1;
    /**
     * Manual turret: how long (s) the stick must keep pushing past a limit before the turret
     * swings around to the other end, so just reaching the limit doesn't start a full swing.
     */
    public static final double TURRET_MANUAL_WRAP_DWELL_SEC = 0.25;
    /**
     * Estimated turret swing speed (deg/s), used to ignore the Limelight while the turret is
     * still swinging after a large move (e.g. wrapping to the other end). Conservative estimate;
     * goBILDA lists ~267 RPM at the kit output at 6 V, i.e. ~580 deg/s at the turret.
     */
    public static final double TURRET_SWING_SPEED_DEG_PER_SEC = 400.0;
    /**
     * Robot turn rate (deg/s) above which, if the target is outside the turret's reach, the
     * turret waits at the end the target will come around to (instead of the nearest end).
     */
    public static final double TURRET_WRAP_MIN_TURN_RATE_DEG_PER_SEC = 10.0;

    // ---- Servo positions ----
    /** Position the servo tests start the turret at (same as TURRET_HOLD_POSITION). */
    public static final double SERVO_TEST_START_POSITION = 0.23;
    /** Flower wedge positions found with ServoTest (right servo is reversed in code). */
    public static final double FLOWER_WEDGE_UP = 0.90;
    public static final double FLOWER_WEDGE_DOWN = 0.22;
    /**
     * Turret starting position: facing forward, toward the intake (= TURRET_FORWARD_POSITION).
     * Main 2026 starts here and returns here when aiming is off.
     */
    public static final double TURRET_HOLD_POSITION = 0.23;

    // ---- Launch on the move (turret lead only; LaunchOnTheMove, TurretTracker) ----
    /**
     * true = while the turret tracks, it also follows the goal as the robot moves sideways and
     * aims ahead of it so the ball (which keeps the robot's velocity) still goes in. Near zero
     * effect while the robot is still. Flywheel speed is not changed for range.
     */
    public static final boolean LOTM_ENABLED = true;
    /**
     * Ball speed along the floor after launch (in/s). The lead is asin(sideways speed / this).
     * Starting estimate - CALIBRATE: strafe past the goal at a steady speed while launching;
     * shots landing on the side the robot is moving toward = too high, raise the lead by
     * lowering this (or raise LOTM_LEAD_GAIN). Or time the flight on video: distance / time.
     */
    public static final double LOTM_BALL_SPEED_IPS = 140.0;
    /** Multiplier on the lead (1 = physics as above), for quick trimming in Panels. */
    public static final double LOTM_LEAD_GAIN = 1.0;
    /** Largest lead (deg) either way. */
    public static final double LOTM_MAX_LEAD_DEG = 20.0;
    /** Smoothing time constant (s) of the Pinpoint velocity used for the lead. */
    public static final double LOTM_VELOCITY_FILTER_SEC = 0.1;
    /** Pose change faster than this (in/s) is a Pinpoint glitch, not motion: velocity reset. */
    public static final double LOTM_MAX_VALID_SPEED_IPS = 150.0;
    /** Keep using the last Limelight goal distance this long (s) after the tag is lost. */
    public static final double LOTM_DISTANCE_HOLD_SEC = 1.0;
    /** No compensation closer than this (in): the bearing math blows up near the goal. */
    public static final double LOTM_MIN_DISTANCE_IN = 12.0;

    // ---- Field position and odometry turret aim (FieldPose, FieldAim, TurretTracker) ----
    // Pedro field coordinates (in): blue values; red is the point mirror (144 - x, 144 - y,
    // heading + 180), the same as the auto poses.
    /**
     * true = while tracking, the turret aims at the goal from the robot's field position
     * (odometry), and the Limelight corrects what's left; it never waits for a target. false =
     * Limelight-only tracking as before (and the all-tags alliance pipeline in TeleOp).
     */
    public static final boolean TURRET_ODOMETRY_AIM_ENABLED = true;
    /** Start poses (blue): PRIMARY = Blue Scoring / Red Audience, SECONDARY = the others. */
    public static final double PRIMARY_START_X = 83.2372;
    public static final double PRIMARY_START_Y = 132.5093;
    public static final double PRIMARY_START_HEADING_DEG = -90.0;
    public static final double SECONDARY_START_X = 82.5;
    public static final double SECONDARY_START_Y = 9.0;
    public static final double SECONDARY_START_HEADING_DEG = 90.0;
    /**
     * Field midline (y, in). The robot aims at its alliance's goal on the half it is in, and
     * switches goals when it crosses the line.
     */
    public static final double FIELD_MIDLINE_Y_IN = 72.0;
    /** The goal only switches once the robot is this far (in) past the midline. */
    public static final double FIELD_MIDLINE_HYSTERESIS_IN = 6.0;
    /**
     * Blue goal aim points (in). Upper = the goal facing the upper half, lower = the one facing
     * the lower half. X: straight in front of the PRIMARY start (82.75 in the path visualizer;
     * at the 2026-12-05 matches the turret locked on within about 2 deg of straight ahead from
     * there). It is not the visualizer's "Blue HIVE" bar at x 95. Y: the middle of each goal when
     * it is tipped UP (we only launch at the tipped-up goal), read off the visualizer's field
     * image to about 0.5 in: 10.75 in either side of the hive's center line (y 70.75). A
     * tipped-down goal is farther out (about 16.4 in). Red's goals are their mirror: upper
     * (61.25, 84.0), lower (61.25, 62.5).
     */
    public static final double BLUE_GOAL_UPPER_X = 82.75;
    public static final double BLUE_GOAL_UPPER_Y = 81.5;
    public static final double BLUE_GOAL_LOWER_X = 82.75;
    public static final double BLUE_GOAL_LOWER_Y = 60.0;
    /** Turret rotation center relative to the robot center (in): forward, left. Assumed 0. */
    public static final double TURRET_CENTER_FORWARD_IN = 0.0;
    public static final double TURRET_CENTER_LEFT_IN = 0.0;
}
