package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.auto.AutoHandoff;
import org.firstinspires.ftc.teamcode.logging.HeadingLog;
import org.firstinspires.ftc.teamcode.logging.HeadingMonitor;
import org.firstinspires.ftc.teamcode.launcher.LaunchOnTheMove;
import org.firstinspires.ftc.teamcode.logging.LaunchLog;
import org.firstinspires.ftc.teamcode.launcher.LaunchSequence;
import org.firstinspires.ftc.teamcode.launcher.LaunchTuning;
import org.firstinspires.ftc.teamcode.lights.RobotLights;
import org.firstinspires.ftc.teamcode.turret.FieldAim;
import org.firstinspires.ftc.teamcode.turret.TurretTracker;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Main 2026", group = "TeleOp")
public class MainTeleOp extends LinearOpMode {
    private final RobotHardware robot = new RobotHardware();
    /** State left by autonomous, or null if TeleOp starts fresh. */
    private AutoHandoff.State handoff = null;
    /** Heading events to heading_log.csv (handoff, driver resets, IMU fallback, ...). */
    private final HeadingMonitor headingMonitor = new HeadingMonitor("Main 2026");

    /** Pinpoint heading from the last update (rad), NaN if it can't be read. */
    private double readPinpointHeading() {
        try {
            return robot.pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    @Override
    public void runOpMode() {
        // Driver Station: short status only (telemetry). Panels (http://192.168.43.1:8001):
        // full detail and graphs (panels).
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        BufferedWriter log = null;
        LaunchLog launchLog = null;
        try {
            // Continuing from autonomous (AutoHandoff): keep the Pinpoint's heading instead of
            // zeroing it, and start the turret and flower wedge where autonomous left them.
            handoff = AutoHandoff.take();
            robot.init(hardwareMap, handoff == null);
            // Bulk reads: one hub command per hub per loop fetches every motor encoder/velocity
            // and digital input (toggles, beam), instead of one command per read (~2-3 ms each;
            // loops were 39-45 ms without it). MANUAL: the cache is cleared once per loop below.
            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
            }
            boolean handoffHeading = handoff != null
                    && Double.isFinite(handoff.pinpointHeadingRad);
            // heading_log.csv: what happened to the handoff (taken / none / expired).
            robot.updatePinpoint();
            double initPinpoint = readPinpointHeading();
            double initImu = robot.readImuYawRadians();
            headingMonitor.log(0, AutoHandoff.getLastTakeStatus(), initPinpoint, initImu,
                    handoff == null ? Double.NaN : handoff.pinpointHeadingRad,
                    handoff == null ? "pinpoint zeroed at INIT" : String.format(Locale.US,
                            "age_s=%.1f;handoff_deg=%.1f;turret=%.3f;wedge=%s",
                            handoff.ageSec, Math.toDegrees(handoff.pinpointHeadingRad),
                            handoff.turretPosition, handoff.flowerWedgeUp ? "UP" : "DOWN"));
            if (handoffHeading) {
                // Re-apply the heading (in case the Pinpoint lost it) and check it took effect:
                // read it back and retry if needed.
                double readBack = robot.setPinpointHeadingVerified(handoff.pinpointHeadingRad);
                boolean applied = Double.isFinite(readBack) && Math.abs(Math.toDegrees(
                        AngleUnit.normalizeRadians(readBack - handoff.pinpointHeadingRad)))
                        <= 1.0;
                headingMonitor.log(0, applied ? "HANDOFF_APPLIED" : "HANDOFF_WRITE_FAILED",
                        readBack, robot.readImuYawRadians(), handoff.pinpointHeadingRad,
                        String.format(Locale.US, "before_deg=%.1f;target_deg=%.1f;"
                                        + "readback_deg=%.1f;writes=%d",
                                Math.toDegrees(initPinpoint),
                                Math.toDegrees(handoff.pinpointHeadingRad),
                                Math.toDegrees(readBack), robot.getLastHeadingWriteTries()));
            }
            // Flower wedge starts UP, or at the UP/DOWN preset autonomous left it in; moves when
            // INIT is pressed.
            boolean wedgeUp = handoff == null || handoff.flowerWedgeUp;
            robot.setFlowerWedgeUp(wedgeUp);
            // Turret starts at the hold position (or where autonomous left it). While tracking is
            // on (gamepad2 X), TurretTracker aims it; otherwise it holds TURRET_HOLD_POSITION
            // after START. Commands are clipped to TURRET_MIN/MAX_POSITION.
            double turretStart = handoff != null && Double.isFinite(handoff.turretPosition)
                    ? handoff.turretPosition : Constants.TURRET_HOLD_POSITION;
            robot.setTurretPosition(turretStart);
            TurretTracker turretTracker = new TurretTracker(turretStart);
            LaunchOnTheMove launchOnTheMove = new LaunchOnTheMove();

            // INIT loop instead of waitForStart() so the lights, Limelight pipeline and the
            // telemetry follow allianceToggle and startPositionToggle until START.
            while (opModeInInit()) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                robot.selectAllianceLimelightPipeline();
                robot.lights.showAlliance(robot.isRedAlliance());
                addInitTelemetry();
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;

            boolean leftStickPreviouslyPressed = false;
            boolean startPreviouslyPressed = false;
            double speed = Constants.DRIVE_FULL_SPEED;
            boolean xPreviouslyPressed = false;
            boolean bPreviouslyPressed = false;
            boolean aPreviouslyPressed = false;
            boolean turretTrackingOn = Constants.TURRET_TRACKING_ON_AT_START;
            boolean dpadUpPreviouslyPressed = false;
            boolean dpadDownPreviouslyPressed = false;
            boolean flywheelOn = false;
            // Flywheel RPM, flywheel PIDF, uptake speeds and all launch-sequence timings live in
            // LaunchTuning (editable in Panels > Configurables; d-pad changes them too).
            // Set when the flywheel is turned off; the launch command (A) is ignored until A is
            // released.
            boolean launchCancelled = false;
            boolean yPreviouslyPressed = false;
            boolean back2PreviouslyPressed = false;
            // Operator actions this loop, written to launch_events once the flywheel is read.
            List<String[]> operatorEvents = new ArrayList<>();
            int lastEmergencyDirection = 0;
            boolean dpadRightPreviouslyPressed = false;
            boolean dpadLeftPreviouslyPressed = false;
            LaunchSequence launchSequence = new LaunchSequence(robot.isBallAtUptake());
            // Flywheel PIDF: robot.setFlywheelRpm() applies the LaunchTuning gains (Panels edits
            // included), compensated for battery voltage.

            // CSV logs in /sdcard/FIRST/data/: main_<time>.csv (every loop), plus
            // launch_events_<time>.csv and shots_<time>.csv (LaunchLog: launch-sequence steps and
            // per-shot timing).
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            launchLog = new LaunchLog(AppUtil.ROBOT_DATA_DIR, stamp);
            String logPath;
            try {
                File dir = AppUtil.ROBOT_DATA_DIR;
                //noinspection ResultOfMethodCallIgnored
                dir.mkdirs();
                File file = new File(dir, "main_" + stamp + ".csv");
                log = new BufferedWriter(new FileWriter(file));
                log.write("t_s,loop_ms,beam_blocked,ball_pending,flywheel_on,setpoint_rpm,"
                        + "actual_rpm,flywheel_ready,shots,launch_held,launch_state,uptake_status,"
                        + "uptake_cmd,uptake_rpm,unjams,unjams_this_ball,intake_power,"
                        + "battery_v,heading_source,pinpoint_ok,pinpoint_deg,imu_deg,"
                        + "drive_heading_deg,vel_fwd_ips,vel_left_ips,goal_dist_in,"
                        + "turret_state,turret_goal_deg,turret_lead_deg,turret_cmd_deg,"
                        + "x_in,y_in,target_visible,tx_deg,ll_age_ms,search_locked,"
                        + "field_x_in,field_y_in,field_heading_deg,field_tracking,aim_goal,"
                        + "odom_bearing_deg,odom_bias_deg,odom_dist_in,ll_pipeline\n");
                logPath = file.getAbsolutePath();
            } catch (IOException e) {
                log = null;
                logPath = "LOG FAILED: " + e.getMessage();
            }
            // Battery: read by robot.setFlywheelRpm() (about every 0.1 s) for the flywheel
            // compensation; this loop logs that reading.
            double volts = Double.NaN;
            double lastFlushSec = 0;
            // Heading: Pinpoint, with the Control Hub IMU as backup. Both were zeroed at INIT,
            // unless continuing from autonomous: then the heading is autonomous's final heading
            // and the IMU (zeroed at INIT) is lined up to it.
            HeadingFusion headingFusion = new HeadingFusion();
            if (handoffHeading) {
                double imuNow = robot.readImuYawRadians();
                headingFusion.reset(handoff.pinpointHeadingRad,
                        Double.isNaN(imuNow) ? 0 : imuNow);
            } else {
                headingFusion.reset(0, 0);
            }
            robot.updatePinpoint();
            headingMonitor.log(0, "TELEOP_START", readPinpointHeading(),
                    robot.readImuYawRadians(),
                    handoffHeading ? handoff.pinpointHeadingRad : 0.0,
                    "alliance=" + (robot.isRedAlliance() ? "RED" : "BLUE")
                            + ";from_auto=" + handoffHeading);
            double lastFusedHeading = Double.NaN;

            // Field position for odometry turret aim (TURRET_ODOMETRY_AIM_ENABLED): autonomous's
            // final pose if it handed one over, otherwise the start pose for the alliance and
            // start switches. TeleOp's heading is 0 at the start orientation (the handoff heading
            // is relative to the start pose), so field heading = start heading + heading.
            FieldPose fieldPose = new FieldPose();
            FieldAim fieldAim = new FieldAim(robot.isRedAlliance());
            double[] startPose = FieldAim.startPose(robot.isRedAlliance(),
                    robot.isSecondaryStart());
            double fieldHeadingOffsetRad = startPose[2];
            boolean fieldPoseFromAuto = handoff != null && handoff.hasFieldPose();
            if (fieldPoseFromAuto) {
                fieldPose.reset(handoff.fieldX, handoff.fieldY);
                if (handoffHeading) {
                    fieldHeadingOffsetRad = handoff.fieldHeadingRad - handoff.pinpointHeadingRad;
                }
            } else {
                fieldPose.reset(startPose[0], startPose[1]);
            }
            launchLog.note(0, "FIELD_POSE_START", String.format(Locale.US,
                    "source=%s;x=%.1f;y=%.1f;start_heading_deg=%.1f;odometry_aim=%b",
                    fieldPoseFromAuto ? "AUTO" : "START_POSE", fieldPose.getX(),
                    fieldPose.getY(), Math.toDegrees(fieldHeadingOffsetRad),
                    Constants.TURRET_ODOMETRY_AIM_ENABLED), 0, 0);
            // Last realign write to the Pinpoint, until its read-back is logged.
            double realignWrittenRad = Double.NaN;
            double realignImuRad = Double.NaN;
            double realignWrittenSec = 0;

            ElapsedTime loopTimer = new ElapsedTime();
            double lastLoopSec = loopTimer.seconds();
            while (opModeIsActive()) {
                for (LynxModule hub : hubs) hub.clearBulkCache();
                double nowSec = loopTimer.seconds();
                double dtSec = nowSec - lastLoopSec;
                lastLoopSec = nowSec;
                // All of the alliance's tags, also with odometry aim: at the Limelight's mounting
                // angle only one goal's tags are in view from a shooting position.
                robot.selectAllianceLimelightPipeline();
                robot.refreshLimelightResult();
                boolean pinpointRead = robot.updatePinpoint();
                Pose2D pose = robot.pinpoint.getPosition();
                double imuYaw = robot.readImuYawRadians();

                if (gamepad1.left_stick_button && !leftStickPreviouslyPressed) {
                    speed = speed == Constants.DRIVE_FULL_SPEED
                            ? Constants.DRIVE_SLOW_SPEED : Constants.DRIVE_FULL_SPEED;
                    operatorEvents.add(new String[]{"SPEED",
                            (speed == Constants.DRIVE_FULL_SPEED ? "full" : "slow") + " (GP1 LS)"});
                }
                leftStickPreviouslyPressed = gamepad1.left_stick_button;

                // Heading reset (gamepad1 START), for when the heading is wrong: the driver lines
                // the robot up as at the match start (back against the wall, front facing the
                // drivers' left), then presses START. The heading becomes 0 (Pinpoint zeroed, IMU
                // backup re-aligned), so the start offset applies again exactly as at INIT. Works
                // on the IMU alone if the Pinpoint is down. X/Y are kept.
                if (gamepad1.start && !startPreviouslyPressed) {
                    headingMonitor.log(nowSec, "DRIVER_HEADING_RESET",
                            pose.getHeading(AngleUnit.RADIANS), imuYaw, lastFusedHeading,
                            String.format(Locale.US, "heading_before_deg=%.1f;"
                                            + "drive_heading_before_deg=%.1f;after_deg=0",
                                    Math.toDegrees(lastFusedHeading),
                                    Math.toDegrees(lastFusedHeading
                                            + robot.getHeadingOffsetRadians())));
                    operatorEvents.add(new String[]{"HEADING_RESET", String.format(Locale.US,
                            "GP1 START;heading_before_deg=%.1f", Math.toDegrees(lastFusedHeading))});
                    robot.resetHeading();
                    headingFusion.reset(0, imuYaw);
                    turretTracker.resetHeadingReference(); // the jump is not a robot turn
                    pose = new Pose2D(DistanceUnit.INCH, pose.getX(DistanceUnit.INCH),
                            pose.getY(DistanceUnit.INCH), AngleUnit.RADIANS, 0);
                }
                startPreviouslyPressed = gamepad1.start;

                // Field-centric heading = (Pinpoint, or IMU backup) heading + start offset. If the
                // Pinpoint resets or glitches, HeadingFusion asks for its heading to be corrected.
                // With no heading at all, drive robot-centric instead of stopping.
                boolean pinpointOk = pinpointRead && robot.isPinpointReady();
                double pinpointHeading = pose.getHeading(AngleUnit.RADIANS);
                double fusedHeading = headingFusion.update(pinpointOk, pinpointHeading, imuYaw,
                        nowSec);
                double realignHeading = headingFusion.takeRealignRequest();
                double driftDeg = headingFusion.takeDriftDeg();
                if (!Double.isNaN(driftDeg)) {
                    headingMonitor.log(nowSec, "PINPOINT_DRIFT", String.format(Locale.US,
                            "drift_deg=%.1f;window_s=%.0f (Pinpoint heading crept vs the IMU: "
                                    + "realigned)", driftDeg, Constants.HEADING_DRIFT_WINDOW_SEC));
                }
                HeadingFusion.Source headingSource = headingFusion.getSource();
                // Not once stop is requested: the SDK may already be shutting the hardware down
                // (Pinpoint NOT_READY, loop/freq 0), which is not a real dropout.
                if (!isStopRequested()) {
                    headingMonitor.update(nowSec, pinpointOk, pinpointHeading, imuYaw,
                            fusedHeading, headingSource, robot::getPinpointStatusName,
                            robot::getPinpointDiagnostics);
                }
                // Read-back of the last realign write (first good read after it), to find out why
                // writes landed ~3 deg off on 2026-11-30.
                if (!Double.isNaN(realignWrittenRad) && pinpointOk) {
                    headingMonitor.log(nowSec, "PINPOINT_REALIGN_READBACK", String.format(
                            Locale.US, "written_deg=%.2f;readback_deg=%.2f;error_deg=%.2f;"
                                    + "imu_change_deg=%.2f;after_s=%.3f",
                            Math.toDegrees(realignWrittenRad), Math.toDegrees(pinpointHeading),
                            Math.toDegrees(AngleUnit.normalizeRadians(
                                    pinpointHeading - realignWrittenRad)),
                            Math.toDegrees(AngleUnit.normalizeRadians(imuYaw - realignImuRad)),
                            nowSec - realignWrittenSec));
                    realignWrittenRad = Double.NaN;
                }
                if (!Double.isNaN(realignHeading)) {
                    headingMonitor.log(nowSec, "PINPOINT_REALIGN", String.format(Locale.US,
                            "pinpoint_deg=%.1f;set_to_deg=%.1f (from IMU)",
                            Math.toDegrees(pinpointHeading), Math.toDegrees(realignHeading)));
                    robot.setPinpointHeading(realignHeading);
                    headingFusion.noteRealignWritten();
                    realignWrittenRad = realignHeading;
                    realignImuRad = imuYaw;
                    realignWrittenSec = nowSec;
                }
                double acceptedDeg = headingFusion.takeAcceptedOffsetDeg();
                if (!Double.isNaN(acceptedDeg)) {
                    headingMonitor.log(nowSec, "PINPOINT_ACCEPTED", String.format(Locale.US,
                            "offset_deg=%.2f;writes=%d (realign writes didn't fix it: Pinpoint "
                                    + "used as it is)", acceptedDeg,
                            Constants.HEADING_REALIGN_MAX_WRITES));
                }
                lastFusedHeading = fusedHeading;
                boolean headingValid = !Double.isNaN(fusedHeading);
                double heading = headingValid
                        ? fusedHeading + robot.getHeadingOffsetRadians() : Double.NaN;

                // Field position (FieldPose) and the goal for the robot's half (FieldAim).
                double fieldHeadingRad = headingValid
                        ? fusedHeading + fieldHeadingOffsetRad : Double.NaN;
                fieldPose.update(pinpointOk, pose.getX(DistanceUnit.INCH),
                        pose.getY(DistanceUnit.INCH), pinpointHeading, fieldHeadingRad, dtSec);
                if (Constants.TURRET_ODOMETRY_AIM_ENABLED) {
                    fieldAim.update(fieldPose.getX(), fieldPose.getY(),
                            fieldPose.getHeadingRad());
                }
                boolean odometryAim = Constants.TURRET_ODOMETRY_AIM_ENABLED && fieldAim.isValid();
                if (fieldAim.isSwitchedThisLoop()) {
                    operatorEvents.add(new String[]{"GOAL_SWITCH", String.format(Locale.US,
                            "goal=%s;x=%.1f;y=%.1f", fieldAim.getGoalName(),
                            fieldPose.getX(), fieldPose.getY())});
                }
                if (fieldPose.isGlitchThisLoop()) {
                    operatorEvents.add(new String[]{"FIELD_POSE_GLITCH", String.format(Locale.US,
                            "pinpoint jump skipped;glitches=%d;x=%.1f;y=%.1f",
                            fieldPose.getGlitches(), fieldPose.getX(), fieldPose.getY())});
                }
                robot.fieldCentricDrive(gamepad1.left_stick_x, -gamepad1.left_stick_y,
                        gamepad1.right_stick_x, headingValid ? heading : 0, speed);
                if (headingSource == HeadingFusion.Source.IMU) {
                    telemetry.addLine("!! Pinpoint lost - using IMU");
                } else if (headingSource == HeadingFusion.Source.NONE) {
                    telemetry.addLine("!! NO HEADING - robot-centric");
                }

                // Flywheel and turret tracking on/off (gamepad2): B toggles the flywheel, X toggles
                // tracking. A ball at the uptake beam does not turn either on. Pressing A (launch)
                // turns the flywheel on if it is off; the sequence then waits for it to reach
                // speed. Turning the flywheel off (B) also stops the uptake: the launch command is
                // cancelled until A is released (holding A does not turn it back on).
                boolean ballPresent = robot.isBallAtUptake();
                if (gamepad2.b && !bPreviouslyPressed) {
                    flywheelOn = !flywheelOn;
                    if (!flywheelOn) launchCancelled = true;
                    operatorEvents.add(new String[]{"FLYWHEEL",
                            (flywheelOn ? "on" : "off") + " (GP2 B)"});
                }
                bPreviouslyPressed = gamepad2.b;
                if (gamepad2.a && !aPreviouslyPressed && !flywheelOn) {
                    flywheelOn = true;
                    operatorEvents.add(new String[]{"FLYWHEEL", "on (GP2 A)"});
                }
                aPreviouslyPressed = gamepad2.a;
                if (gamepad2.x && !xPreviouslyPressed) {
                    turretTrackingOn = !turretTrackingOn;
                    operatorEvents.add(new String[]{"TRACKING",
                            (turretTrackingOn ? "on" : "off") + " (GP2 X)"});
                }
                xPreviouslyPressed = gamepad2.x;
                boolean turretAiming = turretTrackingOn;

                // Flywheel setpoint (gamepad2): d-pad up/down adjusts LaunchTuning.FLYWHEEL_RPM by
                // FLYWHEEL_RPM_STEP (also editable in Panels). Commanded before the uptake so the
                // uptake interlock sees this loop's flywheel command.
                if (gamepad2.dpad_up && !dpadUpPreviouslyPressed) {
                    LaunchTuning.FLYWHEEL_RPM += Constants.FLYWHEEL_RPM_STEP;
                }
                dpadUpPreviouslyPressed = gamepad2.dpad_up;
                if (gamepad2.dpad_down && !dpadDownPreviouslyPressed) {
                    LaunchTuning.FLYWHEEL_RPM -= Constants.FLYWHEEL_RPM_STEP;
                }
                dpadDownPreviouslyPressed = gamepad2.dpad_down;
                LaunchTuning.FLYWHEEL_RPM = Math.max(0,
                        Math.min(Constants.FLYWHEEL_MAX_RPM, LaunchTuning.FLYWHEEL_RPM));
                double flywheelSetpointRpm = LaunchTuning.FLYWHEEL_RPM;
                // Also applies Panels gain edits and the battery-voltage compensation.
                robot.setFlywheelRpm(flywheelOn ? flywheelSetpointRpm : 0);
                double flywheelRpm = robot.getFlywheelRpm();
                volts = robot.getBatteryVolts();

                // Turret: while aiming, TurretTracker uses the turret-mounted Limelight's tx plus
                // Pinpoint heading changes. Gamepad2 left stick X turns the turret to find the goal
                // (e.g. when pushed sideways to it) only until a target is seen, then does nothing
                // until the target has been lost for TURRET_TARGET_LOST_TIMEOUT_SEC or tracking is
                // toggled off. Pushing past a limit swings to the other end. Only a valid, fresh
                // result from the selected alliance pipeline counts as a target. If the Limelight
                // stops sending data, the turret returns to the INIT (hold) position until it
                // comes back. When not aiming, the turret holds and the tracker starts fresh.
                LLResult vision = robot.getLatestLimelightResult();
                // Launch on the move: robot velocity (Pinpoint) and goal distance (Limelight),
                // updated every loop so the velocity is current when aiming starts.
                double goalDistanceIn = RobotHardware.getTargetDistanceInches(vision,
                        robot.getSelectedVisionPipeline());
                // The Limelight's distance when it has one (needs 3D), else odometry's.
                double lotmDistanceIn = Double.isFinite(goalDistanceIn) ? goalDistanceIn
                        : odometryAim ? fieldAim.getDistanceIn() : Double.NaN;
                launchOnTheMove.update(pinpointOk, pose.getX(DistanceUnit.INCH),
                        pose.getY(DistanceUnit.INCH), pinpointHeading, lotmDistanceIn, dtSec);
                turretTracker.setTranslation(launchOnTheMove.getForwardIps(),
                        launchOnTheMove.getLeftIps(), launchOnTheMove.getDistanceIn());
                boolean targetVisible = vision != null && vision.isValid()
                        && vision.getPipelineIndex() == robot.getSelectedVisionPipeline()
                        && vision.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
                double txDeg = targetVisible ? vision.getTx() : Double.NaN;
                // Odometry aim: the turret aims from the field position every loop (it never
                // waits for a target), and the Limelight corrects it when it sees the goal.
                turretTracker.setFieldAim(odometryAim,
                        odometryAim ? fieldAim.getBearingDeg() : Double.NaN,
                        odometryAim ? fieldAim.getGoalId() : -1);
                if (turretAiming && !TurretTracker.isLimelightReceiving(vision)
                        && !odometryAim) {
                    robot.setTurretPosition(turretTracker.limelightLost());
                } else if (turretAiming) {
                    double turretPosition = turretTracker.update(
                            headingValid ? heading : Double.NaN,
                            targetVisible, txDeg,
                            vision != null ? vision.getControlHubTimeStampNanos()
                                    : Long.MIN_VALUE, // new frame detection
                            0, // no always-on manual override
                            -gamepad2.left_stick_x, // stick right = clockwise; locks out on target
                            dtSec);
                    robot.setTurretPosition(turretPosition);
                } else {
                    robot.setTurretPosition(Constants.TURRET_HOLD_POSITION);
                    turretTracker = new TurretTracker(Constants.TURRET_HOLD_POSITION);
                }

                // Emergency (gamepad2): hold RB = intake + uptake full forward, LB = full
                // reverse. Holding both cancels out and leaves the normal controls in charge.
                int emergencyDirection = (gamepad2.right_bumper ? 1 : 0)
                        - (gamepad2.left_bumper ? 1 : 0);
                boolean emergency = emergencyDirection != 0;
                if (emergencyDirection != lastEmergencyDirection) {
                    operatorEvents.add(new String[]{"EMERGENCY", emergencyDirection > 0
                            ? "FWD (GP2 RB)" : emergencyDirection < 0 ? "REV (GP2 LB)" : "off"});
                }
                lastEmergencyDirection = emergencyDirection;

                // Launch command (gamepad2): hold A. The press turns the flywheel on (above); after
                // the flywheel is turned off with B, A is ignored until it is released.
                if (!gamepad2.a) launchCancelled = false;
                boolean launchHeld = gamepad2.a && !launchCancelled;
                boolean launchActive = launchHeld && flywheelOn && !emergency;

                // Driver intake (gamepad2): right trigger forward, left trigger reverse.
                double driverIntakePower = gamepad2.right_trigger - gamepad2.left_trigger;
                if (Math.abs(driverIntakePower) < Constants.TRIGGER_DEADBAND) driverIntakePower = 0;

                // Uptake feed speed (gamepad2): d-pad right/left adjusts
                // LaunchTuning.UPTAKE_FEED_PERCENT by 5% (also editable in Panels). Loading uses
                // the slower LaunchTuning.UPTAKE_LOAD_PERCENT.
                if (gamepad2.dpad_right && !dpadRightPreviouslyPressed) {
                    LaunchTuning.UPTAKE_FEED_PERCENT += Constants.UPTAKE_SPEED_STEP_PERCENT;
                }
                dpadRightPreviouslyPressed = gamepad2.dpad_right;
                if (gamepad2.dpad_left && !dpadLeftPreviouslyPressed) {
                    LaunchTuning.UPTAKE_FEED_PERCENT -= Constants.UPTAKE_SPEED_STEP_PERCENT;
                }
                dpadLeftPreviouslyPressed = gamepad2.dpad_left;
                LaunchTuning.UPTAKE_FEED_PERCENT =
                        Math.max(0, Math.min(100, LaunchTuning.UPTAKE_FEED_PERCENT));
                double uptakeSpeedPercent = LaunchTuning.UPTAKE_FEED_PERCENT;
                double uptakeTargetRpm = Constants.UPTAKE_MAX_RPM * uptakeSpeedPercent / 100.0;
                double uptakeLoadRpm = Constants.UPTAKE_MAX_RPM
                        * Math.max(0, Math.min(100, LaunchTuning.UPTAKE_LOAD_PERCENT)) / 100.0;

                // Loading and launching (LaunchSequence):
                // - RT intake runs the uptake too until a ball reaches the beam; the uptake then
                //   waits there while the intake keeps following RT.
                // - Holding A (flywheel on) feeds one ball at a time: wait for the flywheel to
                //   recover, feed with the intake stopped until the shot, then intake + uptake
                //   until the next ball reaches the beam, and repeat.
                // - A stuck ball (no shot) is reversed until it is back at the beam, then pushed
                //   at 100% until it launches.
                LaunchSequence.State launchState = launchSequence.update(ballPresent, launchActive,
                        driverIntakePower > 0 && !emergency,
                        flywheelOn ? flywheelSetpointRpm : 0, flywheelRpm, dtSec);
                // Emergency reverse pushes balls back out; forget any ball in the uptake.
                if (emergency && emergencyDirection < 0) launchSequence.clearPendingBall();

                boolean uptakeForwardAllowed = robot.isUptakeForwardAllowed();
                double intakePower;
                double uptakeCmd; // logged: RPM when running closed loop, power otherwise
                String uptakeStatus;
                if (emergency) {
                    intakePower = emergencyDirection;
                    robot.setUptakePower(emergencyDirection);
                    uptakeCmd = emergencyDirection;
                    uptakeStatus = emergencyDirection > 0 ? "EMERGENCY FWD" : "EMERGENCY REV";
                } else {
                    switch (launchState) {
                        case LOADING:
                            // Staging up to the beam only, so the flywheel interlock is bypassed.
                            // Slow (LaunchTuning.UPTAKE_LOAD_PERCENT) so the ball stops at the beam.
                            robot.setUptakeLoadRpm(uptakeLoadRpm);
                            uptakeCmd = uptakeLoadRpm;
                            // While launching, a ball that doesn't reach the beam in time gets a
                            // short intake reverse to free it (LaunchSequence intake jam-clear).
                            intakePower = !launchActive ? driverIntakePower
                                    : launchSequence.isIntakeReversing()
                                    ? launchSequence.getIntakeUnjamPower()
                                    : LaunchTuning.LAUNCH_INTAKE_POWER;
                            uptakeStatus = launchSequence.isIntakeReversing()
                                    ? "LOADING (INTAKE UNJAM)" : "LOADING";
                            break;
                        case FEEDING:
                            robot.setUptakeRpm(uptakeTargetRpm);
                            uptakeCmd = uptakeForwardAllowed ? uptakeTargetRpm : 0;
                            // Intake off, except short pulses that push a ball still sitting in
                            // the beam onto the uptake rollers.
                            intakePower = launchSequence.isIntakeNudging()
                                    ? LaunchTuning.NUDGE_INTAKE_POWER : 0;
                            uptakeStatus = !uptakeForwardAllowed ? "FEEDING (BLOCKED)"
                                    : launchSequence.isIntakeNudging() ? "FEEDING (NUDGE)"
                                    : "FEEDING";
                            break;
                        case SETTLING:
                            robot.setUptakePower(0);
                            uptakeCmd = 0;
                            intakePower = 0;
                            uptakeStatus = "SETTLING AFTER SHOT";
                            break;
                        case REVERSING:
                            robot.setUptakePower(LaunchTuning.UNJAM_POWER);
                            uptakeCmd = LaunchTuning.UNJAM_POWER;
                            intakePower = 0;
                            uptakeStatus = launchSequence.isPrestaging()
                                    ? "PRE-STAGE - REVERSING TO BEAM" : "STUCK - REVERSING";
                            break;
                        case PUSHING:
                            robot.setUptakePower(LaunchTuning.STUCK_PUSH_POWER);
                            uptakeCmd = uptakeForwardAllowed
                                    ? LaunchTuning.STUCK_PUSH_POWER : 0;
                            intakePower = launchSequence.isIntakeNudging()
                                    ? LaunchTuning.NUDGE_INTAKE_POWER : 0;
                            uptakeStatus = launchSequence.isIntakeNudging()
                                    ? "STUCK - PUSHING 100% (NUDGE)" : "STUCK - PUSHING 100%";
                            break;
                        case WAITING:
                            robot.setUptakePower(0);
                            uptakeCmd = 0;
                            intakePower = 0;
                            uptakeStatus = "WAITING FOR FLYWHEEL";
                            break;
                        case STUCK:
                            robot.setUptakePower(0);
                            uptakeCmd = 0;
                            intakePower = 0;
                            uptakeStatus = "STUCK - CLEAR MANUALLY";
                            break;
                        case HOLDING:
                        case IDLE:
                        default:
                            robot.setUptakePower(0);
                            uptakeCmd = 0;
                            intakePower = driverIntakePower;
                            uptakeStatus = launchState == LaunchSequence.State.HOLDING
                                    ? "BALL READY" : "OFF";
                            break;
                    }
                }
                robot.setIntakePower(intakePower);
                double uptakeRpm = robot.getUptakeRpm();
                double xIn = pose.getX(DistanceUnit.INCH);
                double yIn = pose.getY(DistanceUnit.INCH);
                double driveHeadingDeg = headingValid
                        ? AngleUnit.normalizeDegrees(Math.toDegrees(heading)) : Double.NaN;
                launchLog.setAimContext(goalDistanceIn, targetVisible, txDeg,
                        turretAiming ? String.valueOf(turretTracker.getState()) : "OFF",
                        turretTracker.getAimAngleDeg(), turretTracker.getLeadDeg(),
                        turretTracker.getCommandedAngleDeg(), LaunchTuning.LOTM_ENABLED,
                        launchOnTheMove.getForwardIps(), launchOnTheMove.getLeftIps(), xIn, yIn,
                        driveHeadingDeg);
                launchLog.update(nowSec, launchSequence, launchState, launchActive, ballPresent,
                        flywheelOn ? flywheelSetpointRpm : 0, flywheelRpm, uptakeRpm,
                        intakePower, volts, robot.getFlywheelPidfScale());

                // Flower wedge (gamepad2): Y toggles between the up and down presets.
                if (gamepad2.y && !yPreviouslyPressed) {
                    wedgeUp = !wedgeUp;
                    robot.setFlowerWedgeUp(wedgeUp);
                    operatorEvents.add(new String[]{"WEDGE", (wedgeUp ? "UP" : "DOWN") + " (GP2 Y)"});
                }
                yPreviouslyPressed = gamepad2.y;

                // Launch on the move (gamepad2 BACK): toggles the turret lead / sideways-motion
                // tracking. Flips LaunchTuning.LOTM_ENABLED, so Panels shows the same state.
                // (Not START: START + A/B on the Driver Station reassigns the gamepad.)
                if (gamepad2.back && !back2PreviouslyPressed) {
                    LaunchTuning.LOTM_ENABLED = !LaunchTuning.LOTM_ENABLED;
                    operatorEvents.add(new String[]{"LOTM",
                            (LaunchTuning.LOTM_ENABLED ? "on" : "off") + " (GP2 BACK)"});
                }
                back2PreviouslyPressed = gamepad2.back;

                // Operator actions to launch_events (event, detail), with this loop's flywheel.
                for (String[] e : operatorEvents) {
                    launchLog.note(nowSec, e[0], e[1], flywheelOn ? flywheelSetpointRpm : 0,
                            flywheelRpm);
                }
                operatorEvents.clear();

                // ---- Log (flushed about once a second) ----
                if (log != null) {
                    try {
                        log.write(String.format(Locale.US,
                                "%.4f,%.2f,%d,%d,%d,%.0f,%.1f,%d,%d,%d,%s,%s,%.2f,%.1f,%d,%d,%.2f,"
                                        + "%.2f",
                                nowSec, dtSec * 1000.0, ballPresent ? 1 : 0,
                                launchSequence.isBallPending() ? 1 : 0, flywheelOn ? 1 : 0,
                                flywheelOn ? flywheelSetpointRpm : 0, flywheelRpm,
                                launchSequence.isFlywheelReady() ? 1 : 0,
                                launchSequence.getShots(), launchHeld ? 1 : 0, launchState,
                                uptakeStatus.replace(' ', '_'), uptakeCmd, uptakeRpm,
                                launchSequence.getUnjams(), launchSequence.getUnjamsThisBall(),
                                intakePower, volts)
                                + String.format(Locale.US, ",%s,%d,%.1f,%.1f,%.1f",
                                headingSource, pinpointOk ? 1 : 0,
                                Math.toDegrees(pinpointHeading), Math.toDegrees(imuYaw),
                                headingValid ? AngleUnit.normalizeDegrees(Math.toDegrees(heading))
                                        : Double.NaN)
                                + String.format(Locale.US, ",%.1f,%.1f,%.1f,%s,%.1f,%.2f,%.1f",
                                launchOnTheMove.getForwardIps(), launchOnTheMove.getLeftIps(),
                                launchOnTheMove.getDistanceIn(),
                                turretAiming ? turretTracker.getState() : "OFF",
                                turretTracker.getAimAngleDeg(), turretTracker.getLeadDeg(),
                                turretTracker.getCommandedAngleDeg())
                                + String.format(Locale.US, ",%.1f,%.1f,%d,%.2f,%s,%d",
                                xIn, yIn, targetVisible ? 1 : 0, txDeg,
                                vision != null ? String.valueOf(vision.getStaleness()) : "",
                                turretAiming && turretTracker.isSearchLocked() ? 1 : 0)
                                + String.format(Locale.US,
                                ",%.1f,%.1f,%.1f,%d,%s,%.1f,%.1f,%.1f,%d\n",
                                fieldPose.getX(), fieldPose.getY(),
                                Double.isFinite(fieldHeadingRad) ? AngleUnit.normalizeDegrees(
                                        Math.toDegrees(fieldHeadingRad)) : Double.NaN,
                                fieldPose.isTracking() ? 1 : 0, fieldAim.getGoalName(),
                                fieldAim.getBearingDeg(), turretTracker.getFieldBiasDeg(),
                                fieldAim.getDistanceIn(), robot.getSelectedVisionPipeline()));
                        if (nowSec - lastFlushSec > 1.0) {
                            log.flush();
                            lastFlushSec = nowSec;
                        }
                    } catch (IOException e) {
                        logPath = "LOG WRITE FAILED: " + e.getMessage();
                        log = null;
                    }
                }

                // Lights: police lights while the launch command runs (A held, flywheel on);
                // otherwise alliance color, or purple/green snakes with a ball loaded (green
                // pulse instead when tracking is on and the turret is not on the goal).
                // Warnings blink on the two 12-LED segments, highest first: endgame (last 10 s),
                // ball stuck, no heading, Limelight not sending.
                boolean lightsAimed = !turretAiming || RobotLights.isAimed(targetVisible, txDeg,
                        turretTracker.getLeadDeg());
                robot.lights.setWarning(RobotLights.pickWarning(
                        RobotLights.isEndgameWarning(nowSec),
                        launchState == LaunchSequence.State.STUCK,
                        headingSource == HeadingFusion.Source.NONE,
                        !TurretTracker.isLimelightReceiving(vision)));
                robot.lights.update(robot.isRedAlliance(), launchActive, ballPresent, flywheelOn,
                        flywheelSetpointRpm, flywheelRpm, lightsAimed);
                double targetDistanceIn = RobotHardware.getTargetDistanceInches(vision,
                        robot.getSelectedVisionPipeline());

                // ---- Driver Station: alerts (only when they apply), then a short status ----
                if (launchState == LaunchSequence.State.STUCK) {
                    telemetry.addLine("!! BALL STUCK - release A or hold LB");
                }
                if (gamepad2.a && launchCancelled) {
                    telemetry.addLine("!! Launch cancelled (flywheel off) - release A");
                }
                if (emergency) {
                    telemetry.addLine("!! EMERGENCY " + (emergencyDirection > 0 ? "FWD" : "REV"));
                }
                if (log == null || launchLog.getError() != null) {
                    telemetry.addLine("!! Log not recording");
                }
                String tuned = LaunchTuning.changedFromDefaults();
                if (!tuned.isEmpty()) telemetry.addLine("!! Panels tuning active: " + tuned);
                telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
                telemetry.addData("Setpoint (RPM)", "%.0f", flywheelSetpointRpm);
                telemetry.addData("Actual (RPM)", "%.0f", flywheelRpm);
                telemetry.addData("Target dist (in)", Double.isNaN(targetDistanceIn)
                        ? "no target" : String.format(Locale.US, "%.1f", targetDistanceIn));
                telemetry.addData("Tracking", turretAiming ? "ON" : "OFF");
                telemetry.addData("Aim", odometryAim
                        ? String.format(Locale.US, "ODOMETRY %s goal, %.0f in (Limelight corrects)",
                        fieldAim.getGoalName(), fieldAim.getDistanceIn())
                        : "Limelight only");
                telemetry.addData("Field pos", "%.0f, %.0f%s", fieldPose.getX(), fieldPose.getY(),
                        fieldPose.isTracking() ? "" : " (holding: Pinpoint not ready)");
                if (turretAiming) {
                    telemetry.addData("Turret search (GP2 LS)",
                            turretTracker.isSearchLocked() ? "LOCKED (target)" : "available");
                }
                telemetry.addData("Launch on move (GP2 BACK)",
                        LaunchTuning.LOTM_ENABLED ? "ON" : "OFF");
                telemetry.update();

                // ---- Panels: full detail; plain numbers so they can be graphed ----
                panels.addData("Flywheel on", flywheelOn ? 1.0 : 0.0);
                panels.addData("Flywheel setpoint (RPM)",
                        (double) Math.round(flywheelOn ? flywheelSetpointRpm : 0));
                panels.addData("Flywheel actual (RPM)", (double) Math.round(flywheelRpm));
                panels.addData("Flywheel selected (RPM)", (double) Math.round(flywheelSetpointRpm));
                PIDFCoefficients pidf = robot.getFlywheelPidf();
                panels.addData("Flywheel PIDF", String.format(Locale.US,
                        "P %.2f I %.2f D %.2f F %.2f (x%.3f battery)", pidf.p, pidf.i, pidf.d,
                        pidf.f, robot.getFlywheelPidfScale()));
                panels.addData("Target distance (in)", targetDistanceIn);
                panels.addData("Launch active", launchActive ? 1.0 : 0.0);
                panels.addData("Launch state", String.valueOf(launchState));
                panels.addData("Uptake status", uptakeStatus);
                panels.addData("Uptake setpoint (RPM)", (double) Math.round(
                        launchState == LaunchSequence.State.LOADING
                                || launchState == LaunchSequence.State.FEEDING
                                ? uptakeCmd : 0));
                panels.addData("Uptake actual (RPM)", (double) Math.round(uptakeRpm));
                panels.addData("Uptake speed (%)", uptakeSpeedPercent);
                panels.addData("Uptake forward allowed", uptakeForwardAllowed ? 1.0 : 0.0);
                panels.addData("Ball at beam", ballPresent ? 1.0 : 0.0);
                panels.addData("Ball in uptake, not shot",
                        launchSequence.isBallPending() ? 1.0 : 0.0);
                panels.addData("Shots", launchSequence.getShots());
                panels.addData("Unjams", launchSequence.getUnjams());
                panels.addData("Unjams on this ball", launchSequence.getUnjamsThisBall());
                panels.addData("Intake nudging", launchSequence.isIntakeNudging() ? 1.0 : 0.0);
                panels.addData("Intake nudges", launchSequence.getNudges());
                panels.addData("Intake unjams", launchSequence.getIntakeUnjams());
                // Shot timing (LaunchLog): graph these while tuning.
                panels.addData("Flywheel underspeed (RPM)",
                        flywheelOn ? flywheelSetpointRpm - flywheelRpm : 0.0);
                panels.addData("Flywheel ready", launchSequence.isFlywheelReady() ? 1.0 : 0.0);
                panels.addData("Burst shots", launchLog.getBurstShots());
                panels.addData("Burst elapsed (s)", launchLog.getBurstElapsedSec(nowSec));
                panels.addData("Last shot interval (s)", launchLog.getLastIntervalSec());
                panels.addData("Last feed-to-shot (s)", launchLog.getLastFeedToShotSec());
                panels.addData("Last recovery (s)", launchLog.getLastRecoverySec());
                panels.addData("Last load next (s)", launchLog.getLastLoadSec());
                panels.addData("Last RPM at contact", launchLog.getLastContactRpm());
                panels.addData("Last min RPM", launchLog.getLastMinRpm());
                panels.addData("Last burst", launchLog.getLastBurstSummary());
                panels.addData("Panels tuning changed", tuned.isEmpty() ? "none" : tuned);
                panels.addData("Intake power", intakePower);
                panels.addData("Lights", robot.lights.getState() + " / warning "
                        + robot.lights.getWarning());
                panels.addData("Flower wedge", wedgeUp ? "UP" : "DOWN");
                panels.addData("Alliance", robot.isRedAlliance() ? "RED" : "BLUE");
                panels.addData("Start position", robot.getStartPositionName());
                panels.addData("Drive speed", speed);
                panels.addData("Heading source", String.valueOf(headingSource));
                panels.addData("Pinpoint status", pinpointRead
                        ? String.valueOf(robot.pinpoint.getDeviceStatus()) : "READ FAILED");
                panels.addData("Pinpoint heading (deg)", Math.toDegrees(pinpointHeading));
                panels.addData("IMU yaw (deg)", Math.toDegrees(imuYaw));
                panels.addData("IMU pitch (deg)", robot.getImuPitchDegrees());
                panels.addData("IMU roll (deg)", robot.getImuRollDegrees());
                panels.addData("X (in)", pose.getX(DistanceUnit.INCH));
                panels.addData("Y (in)", pose.getY(DistanceUnit.INCH));
                panels.addData("Heading drive (deg)", headingValid
                        ? AngleUnit.normalizeDegrees(Math.toDegrees(heading)) : Double.NaN);
                panels.addData("Turret", turretAiming
                        ? "TRACKING " + turretTracker.getState() : "OFF (hold)");
                panels.addData("Turret position", robot.getTurretPosition());
                panels.addData("Turret search locked", turretTracker.isSearchLocked());
                panels.addData("Turret angle cmd (deg)", turretTracker.getCommandedAngleDeg());
                panels.addData("LOTM lead (deg)", turretTracker.getLeadDeg());
                panels.addData("Field X (in)", fieldPose.getX());
                panels.addData("Field Y (in)", fieldPose.getY());
                panels.addData("Field heading (deg)", Double.isFinite(fieldHeadingRad)
                        ? AngleUnit.normalizeDegrees(Math.toDegrees(fieldHeadingRad)) : Double.NaN);
                panels.addData("Field pose tracking", fieldPose.isTracking() ? 1.0 : 0.0);
                panels.addData("Field pose glitches", fieldPose.getGlitches());
                panels.addData("Aim goal", fieldAim.getGoalName());
                panels.addData("Odometry bearing (deg)", fieldAim.getBearingDeg());
                panels.addData("Odometry bias (deg)", turretTracker.getFieldBiasDeg());
                panels.addData("Odometry goal distance (in)", fieldAim.getDistanceIn());
                panels.addData("LOTM velocity fwd/left (in/s)", String.format(Locale.US,
                        "%.0f / %.0f", launchOnTheMove.getForwardIps(),
                        launchOnTheMove.getLeftIps()));
                panels.addData("LOTM goal distance (in)", launchOnTheMove.getDistanceIn());
                addPanelsVision(panels, vision);
                panels.addData("Battery (V)", volts);
                panels.addData("Battery filtered (V)", robot.getFilteredBatteryVolts());
                panels.addData("Flywheel PIDF scale", robot.getFlywheelPidfScale());
                panels.addData("Log", logPath);
                panels.update();
                idle();
            }
        } finally {
            try {
                robot.stopDrive();
            } finally {
                try {
                    robot.stopMechanisms();
                } finally {
                    try {
                        robot.stopVision();
                    } finally {
                        headingMonitor.log(getRuntime(), "TELEOP_END",
                                headingMonitor.getLossSummary() + ";"
                                        + robot.getPinpointDiagnostics());
                        HeadingLog.close();
                        if (launchLog != null) launchLog.close();
                        if (log != null) {
                            try {
                                log.close();
                            } catch (IOException ignored) {
                                // Nothing else to do at stop.
                            }
                        }
                    }
                }
            }
        }
    }

    /** INIT screen: the two toggle switches and a one-line setup reminder. */
    private void addInitTelemetry() {
        telemetry.addData("Alliance", robot.isRedAlliance() ? "RED" : "BLUE");
        telemetry.addData("Start position", robot.getStartPositionName());
        if (handoff != null) {
            telemetry.addLine(String.format(Locale.US,
                    "From auto (%.0f s ago): heading %.1f deg, turret %.2f, wedge %s",
                    handoff.ageSec, Math.toDegrees(handoff.pinpointHeadingRad),
                    handoff.turretPosition, handoff.flowerWedgeUp ? "UP" : "DOWN"));
        }
        telemetry.addLine("Back to wall, front facing left. Keep still.");
        String tuned = LaunchTuning.changedFromDefaults();
        if (!tuned.isEmpty()) telemetry.addLine("!! Panels tuning active: " + tuned);
    }

    /** Limelight details for Panels. */
    private void addPanelsVision(TelemetryManager panels, LLResult result) {
        panels.addData("Limelight pipeline (requested)", robot.getSelectedVisionPipeline());
        if (result == null) {
            panels.addData("Limelight", "no data");
            return;
        }
        panels.addData("Limelight pipeline (actual)", result.getPipelineIndex());
        panels.addData("Limelight age (ms)", result.getStaleness());
        boolean valid = result.isValid()
                && result.getPipelineIndex() == robot.getSelectedVisionPipeline();
        panels.addData("Limelight", valid ? "target" : "no target");
        if (valid) {
            panels.addData("Limelight tx (deg)", result.getTx());
            panels.addData("Limelight ty (deg)", result.getTy());
        }
    }
}
