package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.AutoHandoff;
import org.firstinspires.ftc.teamcode.AutoLauncher;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.HeadingFusion;
import org.firstinspires.ftc.teamcode.HeadingLog;
import org.firstinspires.ftc.teamcode.HeadingMonitor;
import org.firstinspires.ftc.teamcode.LaunchSequence;
import org.firstinspires.ftc.teamcode.RobotHardware;
import org.firstinspires.ftc.teamcode.ShootLog;
import org.firstinspires.ftc.teamcode.TurretDirection;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Autonomous, routine picked from the alliance and start-position switches (shown during INIT):
 * PRIMARY (Blue Scoring, Red Audience; the hive is already tipped up) runs the path routine
 * below; SECONDARY (Blue Audience, Red Scoring) waits until the Limelight sees a valid target,
 * then launches the preloaded balls, without driving (see {@link AutoMode}).
 *
 * <p>PRIMARY: full autonomous with Pedro paths. Both launches use {@link AutoLauncher} (turret swing, aim,
 * the same LaunchSequence as Main 2026; ends early if the robot runs out of balls):
 * <ol>
 *   <li>Launch 1, turret FORWARD: the preloaded balls, before moving.
 *   <li>Path 1, wedge down; path 2 with the intake on; path 3, wedge up, intake off.
 *   <li>Path 4: the robot ends up backwards, so the turret is pre-turned to REVERSE while
 *       driving; then launch 2, turret REVERSE.
 *   <li>Path 5, wedge down, path 6.
 * </ol>
 * At AUTO_END_SEC a failsafe abandons the routine (stopping any launch) and drives to point 7.
 *
 * <p><b>Possession guard (max 4 balls):</b> each launch only counts as finished-empty once the
 * beam has seen no further ball after the 4th shot (AutoLauncher, AUTO_EMPTY_CONFIRM_SEC; extra
 * balls found are launched too). A launch that ends STUCK or TIMEOUT is retried
 * (AUTO_LAUNCH_EMPTY_RETRIES, time allowing); if the robot still isn't confirmed empty, the next
 * collection steps (flower wedge down, intake on) are skipped, logged as POSSESSION_GUARD /
 * COLLECT_SKIPPED.
 *
 * <p>Logs both launches to /sdcard/FIRST/data/shoot_events_fullauto_&lt;time&gt;.csv (every
 * launch step: LAUNCH_START, SWING_DONE, TURRET, AIMED, STATE, BEAM_*, SHOT, NUDGE, UNJAM,
 * WAIT_NEXT_BALL, NEXT_BALL, LAUNCH_END, plus FAILSAFE) and shots_fullauto_&lt;time&gt;.csv
 * (one row per shot); each launch is one burst.
 *
 * <p>When the OpMode ends (or is stopped early) it hands the heading, turret position and
 * flower wedge UP/DOWN state to Main 2026 (AutoHandoff), which is preselected on the Driver
 * Station. The heading is relative to the start pose (0 = the robot's facing at the start of the
 * match), the frame Main 2026 adds its start offset to.
 */
@SuppressWarnings("unused")
@Autonomous(name = "Full Auto", group = "Autonomous", preselectTeleOp = "Main 2026")
public class FullAuto extends LinearOpMode {
    /** Once this time is reached the auto will abandon what it's doing to go to the end point */
    private static final double AUTO_END_SEC = 27.0;

    /** Most shots per launch (a launch ends early if the robot runs out of balls). */
    private static final int SHOTS = 4;
    /** Longest time (s) for one launch, turret swing and aim included. */
    private static final double SHOOT_TIMEOUT_SEC = 9.0;

    private static final double FAR_FLYWHEEL_RPM = Constants.FLYWHEEL_DEFAULT_RPM;

    private static final double WEDGE_MOVE_MS = 400;
    private static final double INTAKE_DWELL_MS = 1_000;

    private final RobotHardware robot = new RobotHardware();
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private AutoLauncher launcher;
    private ShootLog shootLog;
    /** Loading only (intake + uptake stage a ball at the beam) between launches. */
    private LaunchSequence loadSequence;
    private final ElapsedTime autoTimer = new ElapsedTime();

    private boolean flywheelOn = false;
    private double flywheelSetpointRpm = Constants.FLYWHEEL_DEFAULT_RPM;
    private boolean intakeOn = false;
    /** Turret position held between launches (pre-turned before a REVERSE launch). */
    private double turretHoldPosition = Constants.TURRET_HOLD_POSITION;
    private int launchNumber = 0;
    private String lastLaunchSummary = "-";
    /**
     * Possession guard: true while the robot is known to be empty (start of auto, before the
     * preload launch, counts as clear) or the last launch confirmed it empty. False after a
     * launch (and its retries) ended STUCK or TIMEOUT: collection steps are then skipped.
     */
    private boolean possessionClear = true;
    private boolean routineAtPath7 = false;
    private boolean failsafeTriggered = false;
    /** Routine chosen at START from the alliance and start-position switches. */
    private AutoMode autoMode = AutoMode.PRIMARY;
    /** SECONDARY: waiting for the Limelight to see a target. */
    private boolean waitingForTarget = false;
    private double targetWaitStartSec = 0;
    /** START was pressed (only then is there anything to hand to TeleOp). */
    private boolean started = false;
    /**
     * Last good heading (rad) relative to the start pose, handed to Main 2026 (AutoHandoff).
     * Pedro keeps the Pinpoint in field coordinates, so the start heading is subtracted.
     */
    private double handoffHeadingRad = Double.NaN;
    /**
     * Heading with the Control Hub IMU as backup (same HeadingFusion as Main 2026), in Pedro's
     * field frame: the Pinpoint (through Pedro) normally, the IMU if the Pinpoint isn't ready or
     * its heading jumps (e.g. it reset). Used for the turret's heading assist and the TeleOp
     * handoff; a jump is also written back into Pedro's pose. Pedro's X/Y still come from the
     * Pinpoint only.
     */
    private final HeadingFusion headingFusion = new HeadingFusion();
    private double fusedHeadingRad = Double.NaN;
    /** Heading events to heading_log.csv (shared with Main 2026). */
    private final HeadingMonitor headingMonitor = new HeadingMonitor("Full Auto");

    private Pose start, point1, point2Start, point2, point3Start, point3, point4Start, point4, point4Control1, point5Start, point5, point6Start, point6, point7Start, point7;

    /**
     * Which routine runs, from the alliance and start-position switches:
     * <ul>
     *   <li>PRIMARY (Blue Scoring, Red Audience: the hive is already tipped up): the full path
     *       routine, {@link #autoRoutine()}.
     *   <li>SECONDARY (Blue Audience, Red Scoring): wait until the Limelight sees a valid
     *       alliance target, then launch the preloaded balls; no driving
     *       ({@link #secondaryRoutine()}).
     * </ul>
     */
    public enum AutoMode { PRIMARY, SECONDARY }

    /** Blue + Scoring or Red + Audience = PRIMARY; Blue + Audience or Red + Scoring = SECONDARY. */
    public static AutoMode modeFor(boolean redAlliance, boolean audienceStart) {
        return RobotHardware.isSecondaryStart(redAlliance, audienceStart)
                ? AutoMode.SECONDARY : AutoMode.PRIMARY;
    }

    /**
     * SECONDARY: flywheel off and turret held forward, wait until the Limelight sees a valid
     * target on the alliance pipeline, then spin up and launch the preloaded balls (turret
     * FORWARD).
     * No paths. If no target is ever seen, the robot just keeps waiting (holding its balls).
     */
    public Command secondaryRoutine() {
        return sequential(
                instant(() -> {
                    waitingForTarget = true;
                    targetWaitStartSec = autoTimer.seconds();
                    shootLog.note(targetWaitStartSec, "SECONDARY_WAIT_TARGET",
                            "pipeline=" + robot.getSelectedVisionPipeline(),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                }),
                waitUntil(this::allianceTargetVisible),
                instant(() -> {
                    waitingForTarget = false;
                    flywheelOn = true; // target seen: now spin up (the launch also does)
                    double nowSec = autoTimer.seconds();
                    shootLog.note(nowSec, "SECONDARY_TARGET_SEEN", String.format(Locale.US,
                                    "waited_s=%.2f;tx=%.2f", nowSec - targetWaitStartSec,
                                    robot.getLatestLimelightResult().getTx()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                }),
                launch(SHOTS, TurretDirection.FORWARD)
        );
    }

    /** A fresh, valid Limelight result from the alliance pipeline (reads the Limelight). */
    private boolean allianceTargetVisible() {
        robot.selectAllianceLimelightPipeline();
        robot.refreshLimelightResult();
        LLResult result = robot.getLatestLimelightResult();
        return result != null && result.isValid()
                && result.getPipelineIndex() == robot.getSelectedVisionPipeline()
                && result.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
    }

    /** PRIMARY: the full path routine. */
    public Command autoRoutine() {
        return sequential(
                // launch 1: the preloaded balls, turret forward, before moving
                launch(SHOTS, TurretDirection.FORWARD),

                // path 1, then drop the wedge (only if launch 1 confirmed the robot empty)
                follow(follower, path1()),
                collectWedgeDown(),

                // path 2 with the intake running (only if confirmed empty)
                collectIntake(),
                follow(follower, path2()),

                waitMs(1_500),

                // path 3: wedge back up and intake off
                follow(follower, path3()),
                wedge(true),
                instant(() -> intakeOn = false),

                // path 4: the robot ends up backwards, so turn the turret to REVERSE while
                // driving, then launch 2 (turret reverse)
                instant(() -> {
                    flywheelSetpointRpm = FAR_FLYWHEEL_RPM;
                    turretHoldPosition = TurretDirection.REVERSE.servoPosition();
                }),
                follow(follower, path4()),
                waitForArrival(point4, 4.0, 3.0),
                launch(SHOTS, TurretDirection.REVERSE),

                // path 5: wait until actually at point5 before dropping wedge / intaking (only
                // if launch 2 confirmed the robot empty)
                follow(follower, path5()),
                waitForArrival(point5, 1.5, 2.0),
                collectWedgeDown(),
                //instant(() -> intakeOn = true),
                follow(follower, path6()),
                launch(SHOTS, TurretDirection.REVERSE), // shoot newly picked up set

                wedge(true),
                instant(() -> intakeOn = false),
                instant(() -> routineAtPath7 = true),
                follow(follower, path7()),
                instant(() -> turretHoldPosition = Constants.TURRET_HOLD_POSITION),
                waitForArrival(point7, 1.5, 2.0)


//                waitMs(INTAKE_DWELL_MS),
//
//                // stop the intake and launch again (the launcher runs the intake itself)
//                instant(() -> intakeOn = false),
//                launch(SHOTS, TurretDirection.REVERSE),
//
//                // back to path 5, wedge up, then park with path 7
//                follow(follower, path5()),
//                wedge(true),
//                instant(() -> routineAtPath7 = true),
//                follow(follower, path7())
        );
    }

    /**
     * Possession guard for collecting: intake on only if the last launch confirmed the robot
     * empty (otherwise it stays off, so the robot can't end up holding more than 4).
     */
    private Command collectIntake() {
        return instant(() -> {
            if (possessionClear) {
                intakeOn = true;
            } else {
                intakeOn = false;
                shootLog.note(autoTimer.seconds(), "COLLECT_SKIPPED", "intake stays off",
                        flywheelSetpointRpm, robot.getFlywheelRpm());
            }
        });
    }

    /** Possession guard for collecting from a flower: wedge down only if confirmed empty. */
    private Command collectWedgeDown() {
        return sequential(
                instant(() -> {
                    if (possessionClear) {
                        robot.setFlowerWedgeUp(false);
                    } else {
                        shootLog.note(autoTimer.seconds(), "COLLECT_SKIPPED",
                                "flower wedge stays up", flywheelSetpointRpm,
                                robot.getFlywheelRpm());
                    }
                }),
                waitMs(WEDGE_MOVE_MS)
        );
    }

    private Command wedge(boolean up) {
        return sequential(
                instant(() -> robot.setFlowerWedgePosition(up ? Constants.FLOWER_WEDGE_UP : Constants.FLOWER_WEDGE_DOWN)),
                waitMs(WEDGE_MOVE_MS)
        );
    }

    private Command waitUntilOrTimeout(BooleanSupplier condition, double timeoutSec) {
        final double[] startSec = new double[1];
        return sequential(
                instant(() -> startSec[0] = autoTimer.seconds()),
                waitUntil(() -> condition.getAsBoolean() || autoTimer.seconds() - startSec[0] >= timeoutSec)
        );
    }

    private Command waitForArrival(Pose target, double tolerance, double timeoutSeconds) {
        return waitUntilOrTimeout(() -> {
            Pose current = follower.pose();
            return Math.hypot(current.x() - target.x(), current.y() - target.y()) < tolerance;
        }, timeoutSeconds);
    }

    /**
     * One AutoLauncher launch: swing the turret to the direction, aim, launch up to count balls.
     * Finishes when the launcher does (all shots, out of balls, stuck or SHOOT_TIMEOUT_SEC); the
     * flywheel keeps spinning and the turret holds the launch direction afterwards.
     */
    private Command launch(int count, TurretDirection direction) {
        final int[] retriesLeft = new int[1];
        return sequential(
                instant(() -> {
                    intakeOn = false; // the launcher runs the intake itself
                    launchNumber++;
                    Pose here = follower.pose();
                    headingMonitor.log(autoTimer.seconds(), "LAUNCH_HEADING",
                            String.format(Locale.US, "launch=%d;direction=%s;x=%.1f;y=%.1f",
                                    launchNumber, direction, here.x(), here.y()));
                    retriesLeft[0] = Constants.AUTO_LAUNCH_EMPTY_RETRIES;
                    launcher.start(count, flywheelSetpointRpm, SHOOT_TIMEOUT_SEC, direction);
                }),
                // Possession safety: if the launch ended without confirming the robot empty
                // (STUCK or TIMEOUT), launch again (AUTO_LAUNCH_EMPTY_RETRIES times, time
                // allowing) to clear any ball still inside.
                waitUntil(() -> {
                    if (!launcher.isFinished()) return false;
                    double nowSec = autoTimer.seconds();
                    if (launcher.isConfirmedEmpty() || retriesLeft[0] <= 0
                            || nowSec + Constants.AUTO_LAUNCH_RETRY_TIMEOUT_SEC > AUTO_END_SEC) {
                        return true;
                    }
                    retriesLeft[0]--;
                    shootLog.note(nowSec, "LAUNCH_RETRY", String.format(Locale.US,
                                    "launch=%d;previous=%s;reason=not confirmed empty",
                                    launchNumber, launcher.getSummary()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    launcher.start(count, flywheelSetpointRpm,
                            Constants.AUTO_LAUNCH_RETRY_TIMEOUT_SEC, direction);
                    return false;
                }),
                instant(() -> {
                    possessionClear = launcher.isConfirmedEmpty();
                    if (!possessionClear) {
                        shootLog.note(autoTimer.seconds(), "POSSESSION_GUARD", String.format(
                                        Locale.US, "launch=%d;%s;collection blocked until a "
                                                + "launch confirms the robot empty",
                                        launchNumber, launcher.getSummary()),
                                flywheelSetpointRpm, robot.getFlywheelRpm());
                    }
                    lastLaunchSummary = launchNumber + ": " + launcher.getSummary();
                    launcher.stop(true); // keep the flywheel spinning
                    turretHoldPosition = direction.servoPosition();
                    // Start loading fresh: the launcher fired the balls this one knew about.
                    loadSequence = new LaunchSequence(robot.isBallAtUptake());
                })
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        try {
            robot.init(hardwareMap);
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
            telemetry.setMsTransmissionInterval(100);
            follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);

            for (String name : new String[]{"leftFront", "rightFront", "leftBack", "rightBack"}) {
                hardwareMap.get(DcMotorEx.class, name)
                        .setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }

            robot.setFlowerWedgePosition(Constants.FLOWER_WEDGE_UP);
            robot.setTurretPosition(Constants.TURRET_HOLD_POSITION);
            loadSequence = new LaunchSequence(robot.isBallAtUptake());

            // INIT: alliance, start side and the routine they select follow the switches live.
            while (opModeInInit()) {
                robot.selectAllianceLimelightPipeline();
                robot.lights.showAlliance(robot.isRedAlliance());
                AutoMode mode = modeFor(robot.isRedAlliance(), robot.isAudienceStart());
                telemetry.addData("Alliance", robot.isRedAlliance() ? "RED" : "BLUE");
                telemetry.addData("Starting side", robot.getStartPositionName());
                telemetry.addData("Auto mode", mode);
                telemetry.addLine(mode == AutoMode.PRIMARY
                        ? "PRIMARY: full path routine (hive already tipped up)"
                        : "SECONDARY: wait for Limelight target, then launch 4. No driving.");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            started = true;
            autoMode = modeFor(robot.isRedAlliance(), robot.isAudienceStart());

            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            shootLog = new ShootLog(AppUtil.ROBOT_DATA_DIR, "fullauto_" + stamp);
            launcher = new AutoLauncher(robot, shootLog);

            buildPoses(robot.isRedAlliance());
            follower.setPose(start);
            follower.update();
            // IMU backup: the IMU (zeroed at INIT) is lined up to the start heading.
            double startImu = robot.readImuYawRadians();
            headingFusion.reset(start.heading(), Double.isFinite(startImu) ? startImu : 0);
            headingMonitor.log(0, "AUTO_START", follower.pose().heading(), startImu,
                    start.heading(), String.format(Locale.US,
                            "alliance=%s;start_side=%s;mode=%s;start_heading_deg=%.1f"
                                    + " (field frame)",
                            robot.isRedAlliance() ? "RED" : "BLUE",
                            robot.getStartPositionName(), autoMode,
                            Math.toDegrees(start.heading())));
            shootLog.note(0, "AUTO_MODE", String.format(Locale.US, "mode=%s;alliance=%s;"
                            + "start_side=%s", autoMode,
                    robot.isRedAlliance() ? "RED" : "BLUE", robot.getStartPositionName()),
                    flywheelSetpointRpm, robot.getFlywheelRpm());

            autoTimer.reset();
            double lastLoopSec = autoTimer.seconds();
            // PRIMARY: spin up while the turret locks on. SECONDARY: flywheel stays off until the
            // Limelight sees a target.
            flywheelOn = autoMode == AutoMode.PRIMARY;
            schedule(autoMode == AutoMode.PRIMARY ? autoRoutine() : secondaryRoutine());

            while (opModeIsActive()) {
                double nowSec = autoTimer.seconds();
                double dtSec = nowSec - lastLoopSec;
                lastLoopSec = nowSec;

                // failsafe (PRIMARY only: SECONDARY never drives)
                if (autoMode == AutoMode.PRIMARY && !failsafeTriggered && !routineAtPath7
                        && nowSec >= AUTO_END_SEC) {
                    failsafeTriggered = true;
                    shootLog.note(nowSec, "FAILSAFE", String.format(Locale.US,
                                    "launch_running=%b;x=%.1f;y=%.1f", !launcher.isFinished(),
                                    follower.pose().x(), follower.pose().y()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    Scheduler.reset();
                    if (!launcher.isFinished()) launcher.stop(true);
                    intakeOn = false;
                    robot.setFlowerWedgePosition(Constants.FLOWER_WEDGE_UP);
                    Pose here = follower.pose();
                    schedule(follow(follower, Paths.line(here, point7).linear(here, point7)));
                }

                follower.update();
                updateHeading(nowSec);
                Scheduler.execute();
                updateMechanisms(nowSec, dtSec);

                // Heading for the TeleOp handoff, relative to the start pose (IMU-backed).
                if (Double.isFinite(fusedHeadingRad)) {
                    handoffHeadingRad = AngleUnit.normalizeRadians(
                            fusedHeadingRad - start.heading());
                }

                telemetry.addData("Time(s)", String.format(Locale.US, "%.1f", nowSec));
                telemetry.addData("Auto mode", "%s (%s %s)", autoMode,
                        robot.isRedAlliance() ? "RED" : "BLUE", robot.getStartPositionName());
                if (waitingForTarget) {
                    telemetry.addData("Waiting for Limelight target", "%.1f s",
                            nowSec - targetWaitStartSec);
                }
                if (failsafeTriggered) telemetry.addLine("!! FAILSAFE ACTIVATED !!");
                if (!launcher.isFinished()) {
                    telemetry.addData("Launch " + launchNumber, "%s (%s)",
                            launcher.getSummary(), launcher.getDirection());
                    telemetry.addData("Launch state", launcher.getState());
                    telemetry.addData("Turret", launcher.getTurretStatus());
                } else {
                    telemetry.addData("Last launch", lastLaunchSummary);
                    telemetry.addData("Intake on / ball at uptake", "%b / %b",
                            intakeOn, robot.isBallAtUptake());
                }
                telemetry.addData("Flywheel (RPM)", "%.0f / %.0f", robot.getFlywheelRpm(),
                        flywheelOn ? flywheelSetpointRpm : 0);
                if (shootLog.getError() != null) {
                    telemetry.addData("!! Log error", shootLog.getError());
                }
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                if (follower.currentPath() != null) {
                    telemetry.addData("Distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }
                telemetry.update();
            }
        } finally {
            // Hand the heading and servo positions to TeleOp (Main 2026 INIT), before
            // stopMechanisms() relaxes the servos.
            if (started) {
                AutoHandoff.save(handoffHeadingRad, robot.getTurretPosition(),
                        robot.isFlowerWedgeUp());
                // heading_log.csv: how auto ended and exactly what was handed to TeleOp.
                String reason = autoMode == AutoMode.SECONDARY
                        ? (waitingForTarget ? "secondary: never saw a target (no launch)"
                        : "secondary: launched or stopped (no driving)")
                        : failsafeTriggered ? "failsafe (drove to point 7)"
                        : routineAtPath7 ? "park path (routine reached path 7)"
                        : "stopped mid-routine (driver stop or 30 s timer)";
                double pedroHeading = Double.NaN;
                String where = "";
                if (follower != null) {
                    Pose here = follower.pose();
                    pedroHeading = here.heading();
                    where = String.format(Locale.US, ";x=%.1f;y=%.1f", here.x(), here.y());
                }
                headingMonitor.log(autoTimer.seconds(), "AUTO_END", pedroHeading,
                        robot.readImuYawRadians(), fusedHeadingRad, String.format(Locale.US,
                                "reason=%s;handoff_deg=%.1f (start-relative);"
                                        + "start_deg=%.1f;pinpoint_losses=%d;turret=%.3f;"
                                        + "wedge=%s%s",
                                reason, Math.toDegrees(handoffHeadingRad),
                                start == null ? Double.NaN : Math.toDegrees(start.heading()),
                                headingMonitor.getPinpointLosses(), robot.getTurretPosition(),
                                robot.isFlowerWedgeUp() ? "UP" : "DOWN", where));
            }
            HeadingLog.close();
            try {
                robot.stopMechanisms();
                robot.stopVision();
            } finally {
                if (shootLog != null) shootLog.close();
            }
        }
    }

    /**
     * IMU-backed heading (field frame): Pedro's (Pinpoint) heading, or the IMU if the Pinpoint
     * isn't ready or its heading jumps. On a jump HeadingFusion asks for the correct heading to
     * be written back; it goes into Pedro's pose (X/Y kept as Pedro has them).
     */
    private void updateHeading(double nowSec) {
        double imuYaw = robot.readImuYawRadians();
        double pedroHeading = follower.pose().heading();
        boolean pinpointOk = robot.isPinpointReady() && Double.isFinite(pedroHeading);
        fusedHeadingRad = headingFusion.update(pinpointOk, pedroHeading, imuYaw);
        headingMonitor.update(nowSec, pinpointOk, pedroHeading, imuYaw, fusedHeadingRad,
                headingFusion.getSource());
        double realign = headingFusion.takeRealignRequest();
        if (Double.isFinite(realign)) {
            Pose here = follower.pose();
            double errorDeg = Math.abs(Math.toDegrees(
                    AngleUnit.normalizeRadians(pedroHeading - realign)));
            // Only a big jump (e.g. a Pinpoint reset) is written into Pedro's pose, so IMU lag
            // during a fast turn can't disturb path following.
            boolean write = errorDeg >= Constants.AUTO_HEADING_REALIGN_MIN_DEG;
            headingMonitor.log(nowSec, write ? "PINPOINT_REALIGN" : "PINPOINT_DISAGREE",
                    String.format(Locale.US, "pedro_heading_deg=%.1f;imu_based_deg=%.1f;"
                                    + "error_deg=%.1f;written=%b;x=%.1f;y=%.1f",
                            Math.toDegrees(pedroHeading), Math.toDegrees(realign), errorDeg,
                            write, here.x(), here.y()));
            if (write) {
                follower.setPose(poseFactory.of(here.x(), here.y(), Math.toDegrees(realign)));
            }
        }
    }

    private void updateMechanisms(double nowSec, double dtSec) {
        // During a launch, AutoLauncher drives the turret, flywheel, uptake and intake.
        if (!launcher.isFinished()) {
            launcher.update(nowSec, dtSec, fusedHeadingRad);
            return;
        }

        // Between launches: flywheel at its setpoint, turret held, intake loads to the beam.
        robot.setFlywheelRpm(flywheelOn ? flywheelSetpointRpm : 0);
        double flywheelRpm = robot.getFlywheelRpm();
        robot.setTurretPosition(turretHoldPosition);

        boolean ballPresent = robot.isBallAtUptake();
        double driverIntakePower = intakeOn ? 1.0 : 0.0;
        double indexerLoadRpm = Constants.UPTAKE_MAX_RPM * Constants.UPTAKE_LOAD_SPEED_PERCENT / 100.0;
        LaunchSequence.State loadState = loadSequence.update(ballPresent, false,
                driverIntakePower > 0, flywheelOn ? flywheelSetpointRpm : 0, flywheelRpm, dtSec);
        if (loadState == LaunchSequence.State.LOADING) {
            robot.setUptakeLoadRpm(indexerLoadRpm);
        } else {
            robot.setUptakePower(0);
        }
        robot.setIntakePower(driverIntakePower);
    }

    private Pose pose(double x, double y, double headingDegrees, boolean red) {
        return red
                ? poseFactory.of(144 - x, 144 - y, AngleUnit.normalizeDegrees(headingDegrees + 180))
                : poseFactory.of(x, y, headingDegrees);
    }

    private void buildPoses(boolean red) {
        start = pose(83.2372, 132.6357, -90, red);
        point1 = pose(117.8534, 94.2833, 0, red);
        point2Start = point1;
        point2 = pose(127.67, 94.3124, 0, red);
        point3Start = point2;
        point3 = pose(118.11, 94.3457, 0, red);
        point4Start = point3;
        point4 = pose(94.4022, 11.6843, -90, red);
        point4Control1 = pose(137.629, 63.8705, 0, red);
        point5Start = point4;
        point5 = pose(94.4163, 22.375, -90, red);
        point6Start = point5;
        point6 = pose(94.434, 13.8336, -90, red);
        point7Start = point6;
        point7 = pose(132.924, 21.2809, 180, red);
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }
}
