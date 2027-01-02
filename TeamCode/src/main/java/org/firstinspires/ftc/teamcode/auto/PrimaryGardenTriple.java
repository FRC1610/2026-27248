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
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.config.Modifier;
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
import org.firstinspires.ftc.teamcode.launcher.AutoLauncher;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.HeadingFusion;
import org.firstinspires.ftc.teamcode.logging.HeadingLog;
import org.firstinspires.ftc.teamcode.logging.HeadingMonitor;
import org.firstinspires.ftc.teamcode.launcher.LaunchSequence;
import org.firstinspires.ftc.teamcode.RobotHardware;
import org.firstinspires.ftc.teamcode.logging.LaunchLog;
import org.firstinspires.ftc.teamcode.logging.VisionLog;
import org.firstinspires.ftc.teamcode.turret.FieldAim;
import org.firstinspires.ftc.teamcode.turret.TurretDirection;
import org.firstinspires.ftc.teamcode.turret.TurretTracker;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Autonomous <b>Primary Garden Triple</b>: PRIMARY start only (Blue Scoring, Red Audience), with
 * the robot placed sideways: the intake faces the drivers (blue heading 0, red 180) and the
 * turret is turned 90 deg right during INIT to face the goal. Up to three launches of 4:
 * <ol>
 *   <li>Launch 1: the preloaded balls, before moving.
 *   <li>primaryStarttoGarden with the intake on for the whole path and GARDEN_DWELL_MS at its
 *       end, then primaryGardentoStart with the intake still on (off on arrival). The turret
 *       stays turned 90 deg right.
 *   <li>Wait for the Limelight to see the target ({@link #waitForTarget(String)}), then launch 2.
 *   <li>primaryStarttoFlower1Staging, wedge down, primaryFlower1StagingtoFlower1Intake with the
 *       intake on, then flowerreturntoStart (the wedge goes up AUTO_PARK_WEDGE_UP_DELAY_MS after
 *       leaving the flower; intake off on arrival).
 *   <li>Wait for the target again, then launch 3 (flywheel off after).
 *   <li>primaryFlower2IntaketoParkLeft (fixed park pose; no left/right choice).
 * </ol>
 * <p><b>Time limits:</b> each wait for the target ends TARGET_WAIT_MARGIN_SEC before the park
 * timeout; the robot then parks holding its balls. At the park timeout (gamepad1 d-pad up/down
 * in INIT, default AUTO_PARK_TIMEOUT_DEFAULT_SEC) the failsafe abandons whatever is running and
 * drives to the park pose, unless the park path has already started.
 *
 * <p><b>Possession guard (max 4 balls):</b> the garden and flower trips only run if the last
 * launch confirmed the robot empty (and nothing was collected since); otherwise the trip is
 * skipped (COLLECT_SKIPPED) and the robot goes on to the next target check and launch.
 *
 * <p>Logs to launch_events_primary_garden_&lt;time&gt;.csv and shots_primary_garden_&lt;time&gt;.csv.
 *
 * <p><b>TeleOp handoff:</b> Main 2026's heading is 0 at the <i>normal</i> start orientation
 * (facing the goal), so the heading handed over is relative to that, not to this mode's sideways
 * start. Otherwise field-centric driving would be 90 deg off.
 */
@SuppressWarnings("unused")
@Autonomous(name = "Primary Garden Triple", group = "Autonomous", preselectTeleOp = "Main 2026")
public class PrimaryGardenTriple extends LinearOpMode {
    /** Park timeout (s into auto), set during INIT (gamepad1 d-pad up/down). */
    private double parkTimeoutSec = Constants.AUTO_PARK_TIMEOUT_DEFAULT_SEC;

    /** Turret direction for every launch, and held between them: 90 deg right, at the goal. */
    private static final TurretDirection LAUNCH_DIRECTION = TurretDirection.RIGHT;
    /** Most shots per launch (a launch ends early if the robot runs out of balls). */
    private static final int SHOTS = 4;
    /** Longest time (s) for one launch, turret swing and aim included. */
    private static final double LAUNCH_TIMEOUT_SEC = 9.0;
    private static final double WEDGE_MOVE_MS = 400;
    /** Leaving the flower: the wedge goes up this long (ms) after the return path starts. */
    private static final double AUTO_PARK_WEDGE_UP_DELAY_MS = 250;
    /** Time (ms) at flower 1 with the intake on before leaving. */
    private static final double FLOWER_DWELL_MS = 1_500;
    /** The garden path is cut off after this long (ms), e.g. blocked by balls or the wall. */
    private static final double GARDEN_FOLLOW_TIMEOUT_MS = 3_500;
    /** Stay at the end of the garden path this long (ms) with the intake still running. */
    private static final double GARDEN_DWELL_MS = 500;
    /**
     * Garden path top speed, fraction of the max achievable (0.5 = ~40 in/s). For the whole path:
     * Pedro only coasts down to this limit, so starting it halfway would barely slow the robot.
     */
    private static final double GARDEN_MAX_PATH_SPEED = 0.5;
    /** Garden path: it may finish over the last this fraction (0.05 of 51 in = 2.5 in). */
    private static final double GARDEN_PARAMETRIC_T = 0.05;
    /**
     * Stop waiting for the target this long (s) before the park timeout: about one launch (3.3 to
     * 6 s at the 2026-12-05 matches). Default 26 - 4 = 22 s, as Primary2's hive check.
     */
    private static final double TARGET_WAIT_MARGIN_SEC = 4.0;
    /** Shortest wait (s) for the target, even when already past that limit. */
    private static final double TARGET_WAIT_MIN_SEC = 0.5;
    /**
     * Failsafe: above this blue Y (in), at the start or garden end of the field, park along the
     * park path's curve, which goes around the hive; below it, a straight line.
     */
    private static final double FAILSAFE_CURVE_MIN_BLUE_Y = 110.0;

    private final RobotHardware robot = new RobotHardware();
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private AutoLauncher launcher;
    private LaunchLog launchLog;
    /** Loading only (intake + uptake stage a ball at the beam) between launches. */
    private LaunchSequence loadSequence;
    private final ElapsedTime autoTimer = new ElapsedTime();

    private boolean flywheelOn = false;
    private final double flywheelSetpointRpm = Constants.FLYWHEEL_DEFAULT_RPM;
    private boolean intakeOn = false;
    /** Turret position held between launches. */
    private double turretHoldPosition = LAUNCH_DIRECTION.servoPosition();
    private int launchNumber = 0;
    private String lastLaunchSummary = "-";
    /**
     * True only while the robot is known to be empty: the last launch confirmed it and nothing
     * has been collected since. A collecting trip needs it.
     */
    private boolean possessionClear = false;
    private boolean parkStarted = false;
    private boolean failsafeTriggered = false;
    private boolean waitingForTarget = false;
    private double targetWaitStartSec = 0;
    /** The last wait for the target ended with the Limelight seeing it. */
    private boolean targetSeen = false;
    /** What the routine is doing (telemetry, and the end reason in heading_log.csv). */
    private String step = "launch 1";
    /** Fixed at START from the alliance switch. */
    private boolean red = false;
    /** Limelight pipeline of the PRIMARY start side (only the tags we aim at). */
    private int pipeline = -1;
    /** START was pressed (only then is there anything to hand to TeleOp). */
    private boolean started = false;

    /** Field heading (rad) at which Main 2026's heading is 0 (see the class comment). */
    private double teleOpZeroHeadingRad = 0;
    /** Last good heading (rad) relative to teleOpZeroHeadingRad, for the TeleOp handoff. */
    private double handoffHeadingRad = Double.NaN;
    /** Last good field position (Pedro in): follower.pose() can read (0, 0) after a stop. */
    private double handoffX = Double.NaN;
    private double handoffY = Double.NaN;
    /** Pinpoint heading with the Control Hub IMU as backup, in Pedro's field frame. */
    private final HeadingFusion headingFusion = new HeadingFusion();
    private double fusedHeadingRad = Double.NaN;
    private final VisionLog visionLog = new VisionLog(Constants.AUTO_VISION_LOG_INTERVAL_SEC);
    private final HeadingMonitor headingMonitor = new HeadingMonitor("PrimaryGarden");

    // Poses from auto-paths/Primary-Garden-Path.pp.json (see buildPoses).
    private Pose primaryStart, primaryStarttoGarden;
    private Pose primaryGardentoStartStart, primaryGardentoStart;
    private Pose primaryStarttoFlower1StagingStart, primaryStarttoFlower1Staging;
    private Pose primaryFlower1StagingtoFlower1IntakeStart, primaryFlower1StagingtoFlower1Intake;
    private Pose flowerreturntoStartStart, flowerreturntoStart;
    private Pose primaryFlower2IntaketoParkLeftStart, primaryFlower2IntaketoParkLeft;
    private Pose primaryFlower2IntaketoParkLeftControl1;

    /** The whole routine; see the class comment. */
    public Command autoRoutine() {
        return sequential(
                // launch 1: the preloaded balls, before moving
                launch(false),

                // garden and back, then launch 2
                conditional(() -> possessionClear, gardenTrip(), skipTrip("garden")),
                waitForTarget("GARDEN"),
                conditional(() -> targetSeen, launch(false), instant(() -> { })),

                // flower 1 and back, then launch 3
                conditional(() -> possessionClear, flowerTrip(), skipTrip("flower 1")),
                waitForTarget("FLOWER"),
                conditional(() -> targetSeen, launch(true), instant(this::launchingDone)),

                // park
                instant(() -> {
                    parkStarted = true;
                    step = "park";
                }),
                followToPark(primaryFlower2IntaketoParkLeft(), primaryFlower2IntaketoParkLeft,
                        "start to park", Constants.AUTO_PARK_FROM_START_FOLLOW_TIMEOUT_MS)
        );
    }

    /** Into the garden, a dwell, and back, with the intake on until the robot is at the start. */
    private Command gardenTrip() {
        return sequential(
                instant(() -> step = "garden"),
                collectIntake(),
                followInto(primaryStarttoGarden(), "garden", "GARDEN_INTAKE_END",
                        GARDEN_FOLLOW_TIMEOUT_MS),
                waitMs(GARDEN_DWELL_MS),
                instant(() -> step = "garden to start"),
                follow(follower, primaryGardentoStart()),
                waitForArrival(primaryGardentoStart, 1.5, 2.0),
                instant(() -> intakeOn = false)
        );
    }

    /** Flower 1 with the same safety measures as the other autos, and back near the start. */
    private Command flowerTrip() {
        return sequential(
                instant(() -> step = "flower 1"),
                follow(follower, primaryStarttoFlower1Staging()),
                wedge(false),
                collectIntake(),
                followInto(primaryFlower1StagingtoFlower1Intake(), "flower 1",
                        "FLOWER_INTAKE_END", Constants.FLOWER_INTAKE_FOLLOW_TIMEOUT_MS),
                waitMs(FLOWER_DWELL_MS),

                // The wedge goes up once the robot is moving away from the flower (raising it at
                // the flower can jam it); intake off on arrival.
                instant(() -> step = "flower 1 to start"),
                parallel(
                        follow(follower, flowerreturntoStart()),
                        sequential(waitMs(AUTO_PARK_WEDGE_UP_DELAY_MS), wedge(true))
                ),
                waitForArrival(flowerreturntoStart, 1.5, 2.0),
                instant(() -> intakeOn = false)
        );
    }

    /** Intake on. From here the robot counts as holding balls until a launch empties it. */
    private Command collectIntake() {
        return instant(() -> {
            intakeOn = true;
            possessionClear = false;
        });
    }

    /** Possession guard: balls may still be in the robot, so don't collect more. */
    private Command skipTrip(String name) {
        return instant(() -> launchLog.note(autoTimer.seconds(), "COLLECT_SKIPPED",
                name + " skipped: robot not confirmed empty", flywheelSetpointRpm,
                robot.getFlywheelRpm()));
    }

    /** Nothing left to launch: flywheel off, turret back to forward. */
    private void launchingDone() {
        flywheelOn = false;
        turretHoldPosition = Constants.TURRET_HOLD_POSITION;
    }

    /** A fresh, valid Limelight result from the start-side pipeline (reads the Limelight). */
    private boolean targetVisible() {
        robot.selectLimelightPipeline(pipeline);
        robot.refreshLimelightResult();
        return isTargetVisible(robot.getLatestLimelightResult());
    }

    private boolean isTargetVisible(LLResult result) {
        return TurretTracker.isLimelightReceiving(result) && result.isValid()
                && result.getPipelineIndex() == robot.getSelectedVisionPipeline()
                && result.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
    }

    /**
     * Holds still until the Limelight sees the target or until TARGET_WAIT_MARGIN_SEC before the
     * park timeout (at least TARGET_WAIT_MIN_SEC). Sets targetSeen. Logged as
     * &lt;prefix&gt;_WAIT_TARGET, then &lt;prefix&gt;_TARGET_SEEN or _TARGET_NOT_SEEN.
     */
    private Command waitForTarget(String prefix) {
        final double[] untilSec = new double[1];
        return sequential(
                instant(() -> {
                    step = "waiting for the target";
                    targetSeen = false;
                    waitingForTarget = true;
                    targetWaitStartSec = autoTimer.seconds();
                    untilSec[0] = Math.max(parkTimeoutSec - TARGET_WAIT_MARGIN_SEC,
                            targetWaitStartSec + TARGET_WAIT_MIN_SEC);
                    launchLog.note(targetWaitStartSec, prefix + "_WAIT_TARGET",
                            String.format(Locale.US, "pipeline=%d;wait_until_s=%.1f", pipeline,
                                    untilSec[0]), flywheelSetpointRpm, robot.getFlywheelRpm());
                }),
                waitUntil(() -> {
                    targetSeen = targetVisible();
                    return targetSeen || autoTimer.seconds() >= untilSec[0];
                }),
                instant(() -> {
                    waitingForTarget = false;
                    double nowSec = autoTimer.seconds();
                    launchLog.note(nowSec, prefix + (targetSeen ? "_TARGET_SEEN"
                                    : "_TARGET_NOT_SEEN"),
                            String.format(Locale.US, "waited_s=%.2f",
                                    nowSec - targetWaitStartSec),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                })
        );
    }

    private Command wedge(boolean up) {
        return sequential(
                instant(() -> robot.setFlowerWedgePosition(up ? Constants.FLOWER_WEDGE_UP : Constants.FLOWER_WEDGE_DOWN)),
                waitMs(WEDGE_MOVE_MS)
        );
    }

    /**
     * Drive into the garden or a flower without pushing forever: the path's own overrides let it
     * complete against an obstacle, and the follow is cut off after timeoutMs. Either way the
     * robot then holds where it is. Logged as the given event (timed_out, distance to the end).
     */
    private Command followInto(Path path, String name, String event, double timeoutMs) {
        final double[] startSec = new double[1];
        return sequential(
                instant(() -> startSec[0] = autoTimer.seconds()),
                race(follow(follower, path), waitMs(timeoutMs)),
                instant(() -> {
                    boolean timedOut = follower.following();
                    Pose here = follower.pose();
                    double nowSec = autoTimer.seconds();
                    launchLog.note(nowSec, event, String.format(Locale.US,
                                    "%s;timed_out=%b;elapsed_s=%.2f;to_end_in=%.1f;x=%.1f;y=%.1f",
                                    name, timedOut, nowSec - startSec[0],
                                    follower.distanceToEndpoint(), here.x(), here.y()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    follower.hold(here);
                })
        );
    }

    /**
     * Drive a park path without pushing forever (e.g. against a partner robot): the follow is
     * cut off after timeoutMs, and the robot then holds where it is. Otherwise it waits up to
     * 2 s to settle within 1.5 in of the end, as before. Logged as PARK_PATH_END (timed_out,
     * distance to the end pose, x/y).
     */
    private Command followToPark(Path path, Pose end, String name, double timeoutMs) {
        final double[] startSec = new double[1];
        final boolean[] timedOut = new boolean[1];
        return sequential(
                instant(() -> startSec[0] = autoTimer.seconds()),
                race(follow(follower, path), waitMs(timeoutMs)),
                instant(() -> {
                    timedOut[0] = follower.following();
                    Pose here = follower.pose();
                    double nowSec = autoTimer.seconds();
                    launchLog.note(nowSec, "PARK_PATH_END", String.format(Locale.US,
                                    "%s;timed_out=%b;elapsed_s=%.2f;to_end_in=%.1f;x=%.1f;y=%.1f",
                                    name, timedOut[0], nowSec - startSec[0],
                                    Math.hypot(here.x() - end.x(), here.y() - end.y()),
                                    here.x(), here.y()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    if (timedOut[0]) follower.hold(here);
                }),
                waitUntilOrTimeout(() -> timedOut[0] || Math.hypot(
                        follower.pose().x() - end.x(), follower.pose().y() - end.y()) < 1.5, 2.0)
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
     * One AutoLauncher launch of up to SHOTS balls, turret from LAUNCH_DIRECTION. If it ends
     * without confirming the robot empty it is retried (AUTO_LAUNCH_EMPTY_RETRIES, time allowing)
     * for the balls not launched yet. Afterwards the turret holds LAUNCH_DIRECTION with the
     * flywheel spinning, or after the last launch the flywheel stops and the turret goes forward.
     */
    private Command launch(boolean lastLaunch) {
        final int[] retriesLeft = new int[1];
        final int[] ballsLeft = new int[1];
        // Shots by earlier attempts, so a retry doesn't take an empty robot for an intake jam.
        final int[] shotsFired = new int[1];
        return sequential(
                instant(() -> {
                    intakeOn = false; // the launcher runs the intake itself
                    launchNumber++;
                    step = "launch " + launchNumber;
                    Pose here = follower.pose();
                    headingMonitor.log(autoTimer.seconds(), "LAUNCH_HEADING",
                            String.format(Locale.US, "launch=%d;direction=%s;x=%.1f;y=%.1f",
                                    launchNumber, LAUNCH_DIRECTION, here.x(), here.y()));
                    retriesLeft[0] = Constants.AUTO_LAUNCH_EMPTY_RETRIES;
                    ballsLeft[0] = SHOTS;
                    shotsFired[0] = 0;
                    launcher.start(SHOTS, flywheelSetpointRpm, LAUNCH_TIMEOUT_SEC,
                            LAUNCH_DIRECTION, pipeline);
                }),
                waitUntil(() -> {
                    if (!launcher.isFinished()) return false;
                    double nowSec = autoTimer.seconds();
                    if (launcher.isConfirmedEmpty() || retriesLeft[0] <= 0
                            || nowSec + Constants.AUTO_LAUNCH_RETRY_TIMEOUT_SEC > parkTimeoutSec) {
                        return true;
                    }
                    retriesLeft[0]--;
                    ballsLeft[0] = Math.max(1, ballsLeft[0] - launcher.getShots());
                    shotsFired[0] += launcher.getShots();
                    launchLog.note(nowSec, "LAUNCH_RETRY", String.format(Locale.US,
                                    "launch=%d;previous=%s;reason=%s;max_shots=%d;"
                                            + "shots_already_fired=%d",
                                    launchNumber, launcher.getSummary(),
                                    launcher.isIntakeJamUnresolved() ? "intake jam not cleared"
                                            : "not confirmed empty", ballsLeft[0], shotsFired[0]),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    launcher.start(ballsLeft[0], flywheelSetpointRpm,
                            Constants.AUTO_LAUNCH_RETRY_TIMEOUT_SEC, LAUNCH_DIRECTION, pipeline,
                            Double.NaN, shotsFired[0]);
                    return false;
                }),
                instant(() -> {
                    possessionClear = launcher.isConfirmedEmpty();
                    if (!possessionClear) {
                        launchLog.note(autoTimer.seconds(), "POSSESSION_GUARD", String.format(
                                        Locale.US, "launch=%d;%s;collection blocked until a "
                                                + "launch confirms the robot empty",
                                        launchNumber, launcher.getSummary()),
                                flywheelSetpointRpm, robot.getFlywheelRpm());
                    }
                    lastLaunchSummary = launchNumber + ": " + launcher.getSummary();
                    launcher.stop(!lastLaunch); // keep the flywheel spinning for the next launch
                    if (lastLaunch) launchingDone();
                    // Start loading fresh: the launcher fired the balls this one knew about.
                    loadSequence = new LaunchSequence(robot.isBallAtUptake());
                })
        );
    }

    /**
     * Park-timeout failsafe path, from wherever the robot is. From the start or garden end of the
     * field it uses the park path's control point to go around the hive.
     */
    private Path failsafeParkPath() {
        Pose here = follower.pose();
        Pose park = primaryFlower2IntaketoParkLeft;
        double blueY = red ? 144 - here.y() : here.y();
        return blueY > FAILSAFE_CURVE_MIN_BLUE_Y
                ? Paths.curve(here, primaryFlower2IntaketoParkLeftControl1, park)
                .linear(here, park)
                : Paths.line(here, park).linear(here, park);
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
            // The robot starts sideways: turn the turret 90 deg right, to the goal.
            robot.setTurretPosition(turretHoldPosition);
            loadSequence = new LaunchSequence(robot.isBallAtUptake());

            boolean dpadUpWas = false, dpadDownWas = false;
            while (opModeInInit()) {
                if (gamepad1.dpad_up && !dpadUpWas) {
                    parkTimeoutSec += Constants.AUTO_PARK_TIMEOUT_STEP_SEC;
                }
                if (gamepad1.dpad_down && !dpadDownWas) {
                    parkTimeoutSec -= Constants.AUTO_PARK_TIMEOUT_STEP_SEC;
                }
                parkTimeoutSec = Math.max(Constants.AUTO_PARK_TIMEOUT_MIN_SEC,
                        Math.min(Constants.AUTO_PARK_TIMEOUT_MAX_SEC, parkTimeoutSec));
                dpadUpWas = gamepad1.dpad_up;
                dpadDownWas = gamepad1.dpad_down;

                boolean visible = selectPrimaryPipelineAndCheck();
                robot.lights.showAlliance(robot.isRedAlliance());
                telemetry.addData("Alliance", robot.isRedAlliance() ? "RED" : "BLUE");
                telemetry.addData("Starting side", robot.getStartPositionName());
                if (robot.isSecondaryStart()) {
                    telemetry.addLine("!! WRONG START SWITCH: this auto only runs from the PRIMARY "
                            + "start (Blue Scoring / Red Audience). It will run as PRIMARY !!");
                }
                double initTurnDeg = Math.abs(Math.toDegrees(robot.readImuYawRadians()));
                if (initTurnDeg > Constants.AUTO_INIT_TURNED_WARN_DEG) {
                    telemetry.addLine(String.format(Locale.US, "!! Robot turned %.1f deg since "
                            + "INIT. If it was moving when INIT was pressed, press INIT again "
                            + "with it still (the Pinpoint calibrates at INIT) !!", initTurnDeg));
                }
                telemetry.addLine("Place the robot with the INTAKE FACING THE DRIVERS. "
                        + "The turret points 90 deg right, at the goal.");
                telemetry.addLine("Launch 4, garden, launch 4, flower 1, launch 4, park.");
                telemetry.addData("Limelight pipeline / sees target", "%d / %b", pipeline, visible);
                telemetry.addData("Park timeout", "%.0f s (gp1 d-pad up/down)", parkTimeoutSec);
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            started = true;
            red = robot.isRedAlliance();
            pipeline = primaryPipeline();
            robot.selectLimelightPipeline(pipeline);

            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            launchLog = new LaunchLog(AppUtil.ROBOT_DATA_DIR, "primary_garden_" + stamp);
            launcher = new AutoLauncher(robot, launchLog);

            buildPoses(red);
            // Main 2026 works from the start switches, so use the same start orientation it will.
            teleOpZeroHeadingRad = FieldAim.startPose(red, robot.isSecondaryStart())[2];
            follower.setPose(primaryStart);
            follower.update();
            // IMU backup: the IMU (zeroed at INIT) is lined up to the start heading.
            double startImu = robot.readImuYawRadians();
            headingFusion.reset(primaryStart.heading(), Double.isFinite(startImu) ? startImu : 0);
            headingMonitor.log(0, "AUTO_START", follower.pose().heading(), startImu,
                    primaryStart.heading(), String.format(Locale.US,
                            "alliance=%s;start_side=%s;mode=PRIMARY_GARDEN;start_heading_deg=%.1f"
                                    + " (field frame)", red ? "RED" : "BLUE",
                            robot.getStartPositionName(),
                            Math.toDegrees(primaryStart.heading())));
            launchLog.note(0, "AUTO_MODE", String.format(Locale.US,
                            "mode=PRIMARY_GARDEN;alliance=%s;start_side=%s;park_timeout_s=%.0f",
                            red ? "RED" : "BLUE", robot.getStartPositionName(), parkTimeoutSec),
                    flywheelSetpointRpm, robot.getFlywheelRpm());

            autoTimer.reset();
            double lastLoopSec = autoTimer.seconds();
            flywheelOn = true; // spin up while the turret locks on
            schedule(autoRoutine());

            while (opModeIsActive()) {
                double nowSec = autoTimer.seconds();
                double dtSec = nowSec - lastLoopSec;
                lastLoopSec = nowSec;

                // Park timeout failsafe, unless the park path already started.
                if (!failsafeTriggered && !parkStarted && nowSec >= parkTimeoutSec) {
                    failsafeTriggered = true;
                    launchLog.note(nowSec, "FAILSAFE", String.format(Locale.US,
                                    "park_timeout_s=%.0f;launch_running=%b;"
                                            + "waiting_for_target=%b;step=%s;x=%.1f;y=%.1f",
                                    parkTimeoutSec, !launcher.isFinished(), waitingForTarget,
                                    step, follower.pose().x(), follower.pose().y()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    Scheduler.reset();
                    if (!launcher.isFinished()) launcher.stop(false);
                    launchingDone();
                    waitingForTarget = false;
                    intakeOn = false;
                    robot.setFlowerWedgePosition(Constants.FLOWER_WEDGE_UP);
                    schedule(followToPark(failsafeParkPath(), primaryFlower2IntaketoParkLeft,
                            "failsafe to park", Constants.AUTO_PARK_FROM_START_FOLLOW_TIMEOUT_MS));
                }

                follower.update();
                updateHeading(nowSec);
                // Odometry aim for launches (AutoLauncher picks the goal for the robot's half).
                launcher.setFieldPose(follower.pose().x(), follower.pose().y(), fusedHeadingRad);
                Scheduler.execute();
                updateMechanisms(nowSec, dtSec);

                if (Double.isFinite(fusedHeadingRad)) {
                    handoffHeadingRad = AngleUnit.normalizeRadians(
                            fusedHeadingRad - teleOpZeroHeadingRad);
                }
                // Field position for the handoff: only from a healthy Pinpoint read.
                Pose loopPose = follower.pose();
                if (robot.isPinpointReady() && AutoHandoff.isValidFieldPosition(
                        loopPose.x(), loopPose.y())) {
                    handoffX = loopPose.x();
                    handoffY = loopPose.y();
                }

                telemetry.addData("Time(s)", String.format(Locale.US, "%.1f", nowSec));
                telemetry.addData("Step", failsafeTriggered
                        ? "!! PARK TIMEOUT (was: " + step + ") !!" : step);
                if (waitingForTarget) {
                    telemetry.addData("Waiting for Limelight target", "%.1f s",
                            nowSec - targetWaitStartSec);
                }
                if (!launcher.isFinished()) {
                    telemetry.addData("Launch " + launchNumber, launcher.getSummary());
                    telemetry.addData("Launch state", launcher.getState());
                    telemetry.addData("Turret", launcher.getTurretStatus());
                } else {
                    telemetry.addData("Last launch", lastLaunchSummary);
                    telemetry.addData("Intake on / ball at uptake", "%b / %b",
                            intakeOn, robot.isBallAtUptake());
                }
                telemetry.addData("Flywheel (RPM)", "%.0f / %.0f", robot.getFlywheelRpm(),
                        flywheelOn ? flywheelSetpointRpm : 0);
                if (launchLog.getError() != null) {
                    telemetry.addData("!! Log error", launchLog.getError());
                }
                telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", loopPose.x(), loopPose.y(),
                        Math.toDegrees(fusedHeadingRad));
                telemetry.update();
            }
        } finally {
            // Hand the heading and servo positions to TeleOp (Main 2026 INIT), before
            // stopMechanisms() relaxes the servos.
            if (started) {
                AutoHandoff.save(handoffHeadingRad, robot.getTurretPosition(),
                        robot.isFlowerWedgeUp(), handoffX, handoffY, fusedHeadingRad);
                headingMonitor.log(autoTimer.seconds(), "AUTO_END",
                        follower == null ? Double.NaN : follower.pose().heading(),
                        robot.readImuYawRadians(), fusedHeadingRad, String.format(Locale.US,
                                "reason=%s;handoff_deg=%.1f (relative to the normal start "
                                        + "orientation);pinpoint=[%s];turret=%.3f;wedge=%s;"
                                        + "handoff_x=%.1f;handoff_y=%.1f",
                                failsafeTriggered ? "park timeout during " + step
                                        : "ended during " + step,
                                Math.toDegrees(handoffHeadingRad),
                                headingMonitor.getLossSummary(), robot.getTurretPosition(),
                                robot.isFlowerWedgeUp() ? "UP" : "DOWN", handoffX, handoffY));
            }
            HeadingLog.close();
            try {
                robot.stopMechanisms();
                robot.stopVision();
            } finally {
                if (launchLog != null) launchLog.close();
            }
        }
    }

    /** The PRIMARY start side's pipeline for the alliance switch (Blue Scoring, Red Audience). */
    private int primaryPipeline() {
        boolean redNow = robot.isRedAlliance();
        return RobotHardware.sidePipeline(redNow, redNow);
    }

    /** INIT: follow the alliance switch, and report whether the Limelight sees the target. */
    private boolean selectPrimaryPipelineAndCheck() {
        pipeline = primaryPipeline();
        return targetVisible();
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
        fusedHeadingRad = headingFusion.update(pinpointOk, pedroHeading, imuYaw, nowSec);
        double driftDeg = headingFusion.takeDriftDeg();
        if (!Double.isNaN(driftDeg)) {
            headingMonitor.log(nowSec, "PINPOINT_DRIFT", String.format(Locale.US,
                    "drift_deg=%.1f;window_s=%.0f (Pinpoint heading crept vs the IMU: realigned)",
                    driftDeg, Constants.HEADING_DRIFT_WINDOW_SEC));
        }
        // Not once stop is requested: a Pinpoint shutting down is not a real dropout.
        if (!isStopRequested()) {
            headingMonitor.update(nowSec, pinpointOk, pedroHeading, imuYaw, fusedHeadingRad,
                    headingFusion.getSource(), robot::getPinpointStatusName,
                    robot::getPinpointDiagnostics);
        }
        double realign = headingFusion.takeRealignRequest();
        if (Double.isFinite(realign)) {
            Pose here = follower.pose();
            double errorDeg = Math.abs(Math.toDegrees(
                    AngleUnit.normalizeRadians(pedroHeading - realign)));
            // Only a big jump (e.g. a Pinpoint reset) is written into Pedro's pose, so IMU lag
            // during a fast turn can't disturb path following. A slow-drift correction is
            // written too: it's measured over HEADING_DRIFT_WINDOW_SEC, not IMU lag.
            boolean write = errorDeg >= Constants.AUTO_HEADING_REALIGN_MIN_DEG
                    || !Double.isNaN(driftDeg);
            headingMonitor.log(nowSec, write ? "PINPOINT_REALIGN" : "PINPOINT_DISAGREE",
                    String.format(Locale.US, "pedro_heading_deg=%.1f;imu_based_deg=%.1f;"
                                    + "error_deg=%.1f;written=%b;x=%.1f;y=%.1f",
                            Math.toDegrees(pedroHeading), Math.toDegrees(realign), errorDeg,
                            write, here.x(), here.y()));
            if (write) {
                follower.setPose(poseFactory.of(here.x(), here.y(), Math.toDegrees(realign)));
                headingFusion.noteRealignWritten();
            }
        }
        double acceptedDeg = headingFusion.takeAcceptedOffsetDeg();
        if (!Double.isNaN(acceptedDeg)) {
            headingMonitor.log(nowSec, "PINPOINT_ACCEPTED", String.format(Locale.US,
                    "offset_deg=%.2f;writes=%d (realign writes didn't fix it: Pinpoint used as "
                            + "it is)", acceptedDeg, Constants.HEADING_REALIGN_MAX_WRITES));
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
        visionLog.turretCommand(launchLog, nowSec, robot.getTurretPosition(),
                turretHoldPosition, "hold", flywheelSetpointRpm, flywheelRpm);
        robot.setTurretPosition(turretHoldPosition);
        // Not aiming, but log what the Limelight sees.
        robot.refreshLimelightResult();
        LLResult vision = robot.getLatestLimelightResult();
        visionLog.vision(launchLog, nowSec, vision, robot.getSelectedVisionPipeline(),
                TurretTracker.isLimelightReceiving(vision), isTargetVisible(vision),
                robot.getTurretPosition(), "HOLD", flywheelSetpointRpm, flywheelRpm);

        double indexerLoadRpm = Constants.UPTAKE_MAX_RPM * Constants.UPTAKE_LOAD_SPEED_PERCENT / 100.0;
        LaunchSequence.State loadState = loadSequence.update(robot.isBallAtUptake(), false,
                intakeOn, flywheelOn ? flywheelSetpointRpm : 0, flywheelRpm, dtSec);
        if (loadState == LaunchSequence.State.LOADING) {
            robot.setUptakeLoadRpm(indexerLoadRpm);
        } else {
            robot.setUptakePower(0);
        }
        robot.setIntakePower(intakeOn ? 1.0 : 0.0);
    }

    private Pose pose(double x, double y, double headingDegrees, boolean red) {
        return red
                ? poseFactory.of(144 - x, 144 - y, AngleUnit.normalizeDegrees(headingDegrees + 180))
                : poseFactory.of(x, y, headingDegrees);
    }

    /**
     * Per-path Foresight overrides for driving into a flower (applied while the path runs,
     * reverted after). The flower / wall can stop the robot short of the end pose; with the
     * defaults (parametric T 0.025) the path then never reaches its parametric end, so its
     * timeout never starts and it never completes. Here "at the end" starts earlier, then
     * the path finishes after a short timeout or within a looser distance, approaching slower
     * and braking gentler.
     */
    private Modifier[] flowerIntakeModifiers() {
        ForesightConfig fc = org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig;
        return new Modifier[]{
                fc.parametricTConstraint.at(Constants.FLOWER_INTAKE_PARAMETRIC_T),
                fc.timeoutConstraint.at(Constants.FLOWER_INTAKE_END_TIMEOUT_MS),
                fc.translationalConstraint.at(Constants.FLOWER_INTAKE_TRANSLATIONAL_IN),
                fc.maxPathSpeed.at(Constants.FLOWER_INTAKE_MAX_PATH_SPEED),
                fc.brakeAggression.at(Constants.FLOWER_INTAKE_BRAKE_AGGRESSION)
        };
    }

    /**
     * Poses from auto-paths/Primary-Garden-Path.pp.json (garden X 134 since 2027-01-02), in blue
     * coordinates; for red they are mirrored (pose()). The robot faces the drivers (heading 0) all the way.
     */
    private void buildPoses(boolean red) {
        primaryStart = pose(82.75, 134, 0, red);
        primaryStarttoGarden = pose(134, 134, 0, red);
        primaryGardentoStartStart = pose(134, 134, 0, red);
        primaryGardentoStart = pose(82.75, 134, 0, red);
        primaryStarttoFlower1StagingStart = pose(82.75, 134, 0, red);
        primaryStarttoFlower1Staging = pose(118, 94.75, 0, red);
        primaryFlower1StagingtoFlower1IntakeStart = pose(118, 94.75, 0, red);
        primaryFlower1StagingtoFlower1Intake = pose(127.5, 94.75, 0, red);
        flowerreturntoStartStart = pose(127.5, 94.75, 0, red);
        flowerreturntoStart = pose(82.75, 133, 0, red);
        primaryFlower2IntaketoParkLeftStart = pose(82.75, 133, 0, red);
        primaryFlower2IntaketoParkLeft = pose(128, 49, 0, red);
        primaryFlower2IntaketoParkLeftControl1 = pose(130.75, 100.5, 0, red);
    }

    /**
     * Into the garden, allowed to finish a little short of the end pose (balls or the wall can
     * stop the robot there), as for the flowers, at up to GARDEN_MAX_PATH_SPEED.
     */
    public Path primaryStarttoGarden() {
        ForesightConfig fc = org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig;
        return Paths.line(primaryStart, primaryStarttoGarden)
                .linear(primaryStart, primaryStarttoGarden)
                .with(fc.maxPathSpeed.at(GARDEN_MAX_PATH_SPEED),
                        fc.parametricTConstraint.at(GARDEN_PARAMETRIC_T),
                        fc.timeoutConstraint.at(Constants.FLOWER_INTAKE_END_TIMEOUT_MS),
                        fc.translationalConstraint.at(Constants.FLOWER_INTAKE_TRANSLATIONAL_IN));
    }

    public Path primaryGardentoStart() {
        return Paths.line(primaryGardentoStartStart, primaryGardentoStart)
                .linear(primaryGardentoStartStart, primaryGardentoStart);
    }

    public Path primaryStarttoFlower1Staging() {
        return Paths.line(primaryStarttoFlower1StagingStart, primaryStarttoFlower1Staging)
                .linear(primaryStarttoFlower1StagingStart, primaryStarttoFlower1Staging);
    }

    /** Into flower 1 with the soft end used for flower intakes (flowerIntakeModifiers). */
    public Path primaryFlower1StagingtoFlower1Intake() {
        return Paths.line(primaryFlower1StagingtoFlower1IntakeStart,
                        primaryFlower1StagingtoFlower1Intake)
                .linear(primaryFlower1StagingtoFlower1IntakeStart,
                        primaryFlower1StagingtoFlower1Intake)
                .with(flowerIntakeModifiers());
    }

    public Path flowerreturntoStart() {
        return Paths.line(flowerreturntoStartStart, flowerreturntoStart)
                .linear(flowerreturntoStartStart, flowerreturntoStart);
    }

    /** From near the start to the park pose, around the hive. */
    public Path primaryFlower2IntaketoParkLeft() {
        return Paths.curve(primaryFlower2IntaketoParkLeftStart,
                        primaryFlower2IntaketoParkLeftControl1, primaryFlower2IntaketoParkLeft)
                .linear(primaryFlower2IntaketoParkLeftStart, primaryFlower2IntaketoParkLeft);
    }
}
