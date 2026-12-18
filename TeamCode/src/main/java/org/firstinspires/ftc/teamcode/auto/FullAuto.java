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
 * Autonomous, routine picked from the alliance and start-position switches (shown during INIT):
 * PRIMARY (Blue Scoring, Red Audience; the hive is already tipped up) runs the path routine
 * below; SECONDARY (Blue Audience, Red Scoring) waits until the Limelight sees a valid target,
 * launches the preloaded balls, collects flower 2 while tracking the same goal, launches those,
 * then parks (see {@link #secondaryRoutine()} and {@link AutoMode}).
 *
 * <p>PRIMARY: full autonomous with Pedro paths. Both launches use {@link AutoLauncher} (turret swing, aim,
 * the same LaunchSequence as Main 2026; ends early if the robot runs out of balls):
 * <ol>
 *   <li>Launch 1, turret FORWARD: the preloaded balls, before moving.
 *   <li>primaryStarttoFlower1Staging, wedge down; primaryFlower1StagingtoFlower1Intake with the intake
 *       on; primaryFlower1IntaketoFlower1Staging, wedge up, intake off.
 *   <li>Hive check (only if AUTO_HIVE_CHECK_ENABLED, see {@link #hiveCheck()}): if goal 1 is
 *       still in its original position, primaryFlower1StagingtoStart, launch at goal 1 (turret
 *       FORWARD, flywheel off after), primaryStarttoPark, and the steps below are skipped.
 *   <li>primaryFlower1StagingtoFlower2: the robot ends up backwards, so the turret is pre-turned to
 *       REVERSE while driving; then launch 2, turret REVERSE.
 *   <li>primaryFlower2toFlower2Staging, wedge down, primaryFlower2StagingtoFlower2Intake; launch 3, turret
 *       REVERSE (flywheel off after).
 *   <li>primaryFlower2IntaketoParkRight (park); the wedge goes up once the robot is moving away
 *       from flower 2 (AUTO_PARK_WEDGE_UP_DELAY_MS), not at the flower.
 * </ol>
 * <p><b>Park timeout (both modes):</b> at the park timeout (set during INIT with gamepad1 d-pad
 * up/down, default AUTO_PARK_TIMEOUT_DEFAULT_SEC) a failsafe abandons the routine (stopping any
 * launch, or SECONDARY's wait for a target) and drives straight to the park pose
 * (primaryFlower2IntaketoParkRight's or secondaryFlower2toParkRight's end), unless the routine
 * has already started its park path. Poses: auto-paths/Primary-Auto-Path.pp.json.
 *
 * <p><b>Possession guard (max 4 balls):</b> each launch only counts as finished-empty once the
 * beam has seen no further ball after the 4th shot (AutoLauncher, AUTO_EMPTY_CONFIRM_SEC; extra
 * balls found are launched too). A launch that ends STUCK, TIMEOUT, or out of balls after intake
 * jam-clear pulses that freed nothing is retried for the balls not launched yet
 * (AUTO_LAUNCH_EMPTY_RETRIES, time allowing); if the robot still isn't confirmed empty, the next
 * collection steps (flower wedge down, intake on) are skipped, logged as POSSESSION_GUARD /
 * COLLECT_SKIPPED.
 *
 * <p>Logs both launches to /sdcard/FIRST/data/launch_events_fullauto_&lt;time&gt;.csv (every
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
    /**
     * Park timeout (s into auto): at this time the auto abandons what it's doing and drives to
     * the park pose. Set during INIT (gamepad1 d-pad up/down).
     */
    private double parkTimeoutSec = Constants.AUTO_PARK_TIMEOUT_DEFAULT_SEC;

    /** Where to park: RIGHT (132, 20) or LEFT (132, 51), blue coordinates (see buildPoses). */
    public enum ParkPosition { RIGHT, LEFT }
    /**
     * Park position (gamepad1 d-pad left/right during INIT, only if
     * AUTO_PARK_POSITION_SELECT_ENABLED). Both modes and the park-timeout failsafe use it.
     */
    private ParkPosition parkPosition = ParkPosition.RIGHT;
    /** SECONDARY: seconds to hold before the park path (gamepad2 d-pad up/down in INIT). */
    private double parkWaitSec = Constants.AUTO_PARK_WAIT_DEFAULT_SEC;
    /** SECONDARY: skip collecting flower 2 and the second launch (gamepad2 Y in INIT). */
    private boolean skipFlower = Constants.AUTO_SKIP_FLOWER_DEFAULT;
    /** SECONDARY: holding before the park path right now (for telemetry). */
    private boolean waitingBeforePark = false;
    private double parkWaitStartSec = 0;

    /** Most shots per launch (a launch ends early if the robot runs out of balls). */
    private static final int SHOTS = 4;
    /** Longest time (s) for one launch, turret swing and aim included. */
    private static final double LAUNCH_TIMEOUT_SEC = 9.0;

    private static final double FAR_FLYWHEEL_RPM = Constants.FLYWHEEL_DEFAULT_RPM;

    private static final double WEDGE_MOVE_MS = 400;
    /**
     * Both modes, leaving flower 2 to park: the flower wedge goes up this long (ms) after the
     * park path starts, once the robot is moving away from the flower (raising it at the flower
     * can jam it under the flower).
     */
    private static final double AUTO_PARK_WEDGE_UP_DELAY_MS = 250;
    private static final double INTAKE_DWELL_MS = 1_000;
    /**
     * SECONDARY: the robot turns around on the way to flower 2 staging; the wedge only drops once
     * the heading is within this many degrees of the staging pose's (or after the 2 s timeout).
     */
    private static final double SECONDARY_STAGING_HEADING_TOL_DEG = 10.0;

    private final RobotHardware robot = new RobotHardware();
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private AutoLauncher launcher;
    private LaunchLog launchLog;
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
    /** PRIMARY hive check (hiveCheck()): running now, and what it found. */
    private boolean hiveCheckRunning = false;
    private double hiveCheckStartSec = 0;
    private int hiveCheckMaxTags = 0;
    /** The hive check saw goal 1 still in its original position: go back and launch at it. */
    private boolean hiveNotTipped = false;
    private String hiveCheckResult = null;
    /** PRIMARY: driving back to the start to launch at goal 1 (hive check: not tipped). */
    private boolean returningToGoal1 = false;
    private boolean failsafeTriggered = false;
    /** Routine chosen at START from the alliance and start-position switches. */
    private AutoMode autoMode = AutoMode.PRIMARY;
    /**
     * Limelight side pipelines (only the tags we aim at), fixed at START: the start side's
     * pipeline for FORWARD launches, the same alliance's other side for REVERSE launches (e.g.
     * Blue Scoring: 3 forward, 2 reversed).
     */
    private int startSidePipeline = -1;
    private int oppositeSidePipeline = -1;

    /** Pipeline for a launch with the turret starting in this direction. */
    private int pipelineFor(TurretDirection direction) {
        return direction == TurretDirection.REVERSE ? oppositeSidePipeline : startSidePipeline;
    }

    /** Pipeline for a launch: the start side's when it follows tracking, else by direction. */
    private int launchPipeline(TurretDirection direction, boolean fromTracking) {
        return fromTracking ? startSidePipeline : pipelineFor(direction);
    }

    /**
     * Turret tracking between launches (SECONDARY, driving into flower 2): the turret follows the
     * start-side goal with the Limelight and heading assist, starting from turretHoldPosition.
     * The next launch (fromTracking) carries on from where it points.
     */
    private boolean trackingBetweenLaunches = false;
    private TurretTracker betweenLaunchTracker;
    /** Odometry aim for betweenLaunchTracker (created at the first use, by alliance). */
    private FieldAim betweenLaunchFieldAim;
    /** SECONDARY: waiting for the Limelight to see a target. */
    private boolean waitingForTarget = false;
    /** SECONDARY: the launch is done and the robot is driving to park. */
    private boolean secondaryDriving = false;
    private double targetWaitStartSec = 0;
    /** START was pressed (only then is there anything to hand to TeleOp). */
    private boolean started = false;
    /**
     * Last good heading (rad) relative to the start pose, handed to Main 2026 (AutoHandoff).
     * Pedro keeps the Pinpoint in field coordinates, so the start heading is subtracted.
     */
    private double handoffHeadingRad = Double.NaN;
    /**
     * Last good field position (Pedro in), handed to Main 2026 (AutoHandoff). Read in the loop:
     * once auto is stopped follower.pose() can read (0, 0) (2026-12-05: 5 of 10 autos ended
     * at x=0, y=0), which would start TeleOp's odometry aim in the corner.
     */
    private double handoffX = Double.NaN;
    private double handoffY = Double.NaN;
    /**
     * Heading with the Control Hub IMU as backup (same HeadingFusion as Main 2026), in Pedro's
     * field frame: the Pinpoint (through Pedro) normally, the IMU if the Pinpoint isn't ready or
     * its heading jumps (e.g. it reset). Used for the turret's heading assist and the TeleOp
     * handoff; a jump is also written back into Pedro's pose. Pedro's X/Y still come from the
     * Pinpoint only.
     */
    private final HeadingFusion headingFusion = new HeadingFusion();
    private double fusedHeadingRad = Double.NaN;
    /** VISION / TURRET_CMD rows between launches (VisionLog); launches log their own. */
    private final VisionLog visionLog = new VisionLog(Constants.AUTO_VISION_LOG_INTERVAL_SEC);
    /** Heading events to heading_log.csv (shared with Main 2026). */
    private final HeadingMonitor headingMonitor = new HeadingMonitor("Full Auto");

    /** The follower's start pose: primaryStart or secondaryStart, by mode. */
    private Pose start;
    private Pose primaryStart;
    private Pose secondaryStart, secondaryStarttoPullForwardRotate;
    private Pose secondaryFlower2StagingStart, secondaryFlower2Staging;
    private Pose secondaryFlower2IntakeStart, secondaryFlower2Intake;
    private Pose secondaryPullForwardtoParkStart, secondaryPullForwardtoPark;
    private Pose secondaryFlower2toParkRightStart, secondaryFlower2toParkRight;
    private Pose primaryStarttoFlower1Staging;
    private Pose primaryFlower1StagingtoFlower1IntakeStart, primaryFlower1StagingtoFlower1Intake;
    private Pose primaryFlower1IntaketoFlower1StagingStart, primaryFlower1IntaketoFlower1Staging;
    private Pose primaryFlower1StagingtoFlower2Start, primaryFlower1StagingtoFlower2,
            primaryFlower1StagingtoFlower2Control1;
    private Pose primaryFlower2toFlower2StagingStart, primaryFlower2toFlower2Staging;
    private Pose primaryFlower2StagingtoFlower2IntakeStart, primaryFlower2StagingtoFlower2Intake;
    private Pose primaryFlower2IntaketoParkRightStart, primaryFlower2IntaketoParkRight;
    /** Hive check, not tipped: flower 1 staging back to the start, then start to park. */
    private Pose primaryFlower1StagingtoStartStart, primaryFlower1StagingtoStart;
    private Pose primaryStarttoParkStart, primaryStarttoPark;

    /**
     * Which routine runs, from the alliance and start-position switches:
     * <ul>
     *   <li>PRIMARY (Blue Scoring, Red Audience: the hive is already tipped up): the full path
     *       routine, {@link #autoRoutine()}.
     *   <li>SECONDARY (Blue Audience, Red Scoring): wait until the Limelight sees a valid
     *       alliance target, launch the preloaded balls, collect flower 2, launch those at the
     *       same goal, then park ({@link #secondaryRoutine()}).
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
     * FORWARD). Then:
     * <ol>
     *   <li>secondaryStarttoPullForwardRotate; on arrival, turret to REVERSE.
     *   <li>secondaryFlower2Staging (turns to face away from the goal); once there and turned
     *       (SECONDARY_STAGING_HEADING_TOL_DEG, 2 s timeout), flower wedge down (only if launch 1
     *       confirmed the robot empty).
     *   <li>secondaryFlower2Intake with the intake on and the turret tracking the start-side
     *       goal (still the start-side pipeline).
     *   <li>Launch 2 at the same goal, from where tracking has the turret, with the start-side
     *       pipeline (flywheel off after).
     *   <li>Intake off, wait before park (gamepad2 d-pad in INIT, default 0 s),
     *       secondaryFlower2toParkRight (park left or right); the wedge goes up
     *       AUTO_PARK_WEDGE_UP_DELAY_MS after the park path starts, not at the flower.
     * </ol>
     * With skip flower (gamepad2 Y in INIT): launch the preloads, pull forward, wait before park
     * there, then straight to the park pose with no turn (secondaryPullForwardtoPark).
     * Nothing moves before the target is seen; at the park timeout the robot stops waiting (or
     * launching) and drives straight to the park pose (holding any balls not launched).
     */
    public Command secondaryRoutine() {
        return sequential(
                instant(() -> {
                    waitingForTarget = true;
                    targetWaitStartSec = autoTimer.seconds();
                    launchLog.note(targetWaitStartSec, "SECONDARY_WAIT_TARGET",
                            "pipeline=" + robot.getSelectedVisionPipeline(),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                }),
                waitUntil(this::allianceTargetVisible),
                instant(() -> {
                    waitingForTarget = false;
                    flywheelOn = true; // target seen: now spin up (the launch also does)
                    double nowSec = autoTimer.seconds();
                    launchLog.note(nowSec, "SECONDARY_TARGET_SEEN", String.format(Locale.US,
                                    "waited_s=%.2f;tx=%.2f", nowSec - targetWaitStartSec,
                                    robot.getLatestLimelightResult().getTx()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                }),
                skipFlower ? secondarySkipFlowerRest() : secondaryFlowerRest()
        );
    }

    /**
     * SECONDARY after the target is seen, skip flower (gamepad2 Y in INIT): launch the preloads
     * (flywheel off after), pull forward and wait there (not in front of the flower), then a
     * straight line to the park pose. Both ends face 90 deg, so the robot doesn't turn.
     */
    private Command secondarySkipFlowerRest() {
        return sequential(
                launch(SHOTS, TurretDirection.FORWARD, true), // only launch: flywheel off after
                instant(() -> secondaryDriving = true),
                follow(follower, secondaryStarttoPullForwardRotate()),
                waitForArrival(secondaryStarttoPullForwardRotate, 1.5, 2.0),
                waitBeforePark(),
                instant(() -> routineAtPath7 = true),
                followToPark(secondaryPullForwardtoPark(), secondaryPullForwardtoPark,
                        "pull forward to park", Constants.AUTO_PARK_FOLLOW_TIMEOUT_MS)
        );
    }

    /**
     * Holds where the robot is for parkWaitSec (gamepad2 d-pad up/down in INIT) before the park
     * path, so a partner can finish first. The park timeout still applies and ends it early.
     */
    private Command waitBeforePark() {
        if (parkWaitSec <= 0) return instant(() -> { });
        return sequential(
                instant(() -> {
                    waitingBeforePark = true;
                    parkWaitStartSec = autoTimer.seconds();
                    launchLog.note(parkWaitStartSec, "PARK_WAIT", String.format(Locale.US,
                            "wait_s=%.0f", parkWaitSec), flywheelSetpointRpm,
                            robot.getFlywheelRpm());
                }),
                waitMs(parkWaitSec * 1000),
                instant(() -> waitingBeforePark = false)
        );
    }

    /**
     * SECONDARY after the target is seen, collecting flower 2 (the default): see
     * {@link #secondaryRoutine()}.
     */
    private Command secondaryFlowerRest() {
        return sequential(
                launch(SHOTS, TurretDirection.FORWARD), // launch 1: the preloads, flywheel stays on

                // pull forward; there, turret to REVERSE
                instant(() -> secondaryDriving = true),
                follow(follower, secondaryStarttoPullForwardRotate()),
                waitForArrival(secondaryStarttoPullForwardRotate, 1.5, 2.0),
                instant(() -> turretHoldPosition = TurretDirection.REVERSE.servoPosition()),

                // flower 2 staging (the robot turns around here); once there and facing the
                // flower, flower wedge down (only if launch 1 confirmed the robot empty), then
                // into flower 2 with the intake on and the turret tracking the start-side goal
                follow(follower, secondaryFlower2Staging()),
                waitForArrivalAndHeading(secondaryFlower2Staging, 1.5,
                        SECONDARY_STAGING_HEADING_TOL_DEG, 2.0),
                collectWedgeDown(),
                collectIntake(),
                startTracking(),
                followIntoFlower(secondaryFlower2Intake(), "flower 2"),

                // launch 2: the collected balls, at the same goal (flywheel off after)
                launch(SHOTS, TurretDirection.REVERSE, true, true),

                // park (left or right, chosen in INIT), after the wait before park. The wedge
                // stays down at the flower and only goes up once the robot is moving away on the
                // park path, so it can't jam under the flower.
                instant(() -> intakeOn = false),
                waitBeforePark(),
                instant(() -> routineAtPath7 = true),
                parallel(
                        followToPark(secondaryFlower2toParkRight(), secondaryFlower2toParkRight,
                                "flower 2 to park", Constants.AUTO_PARK_FOLLOW_TIMEOUT_MS),
                        sequential(waitMs(AUTO_PARK_WEDGE_UP_DELAY_MS), wedge(true))
                )
        );
    }

    /**
     * Starts turret tracking of the start-side goal between launches, from turretHoldPosition
     * (REVERSE comes back here if the Limelight stops sending). Ends when the next launch starts.
     */
    private Command startTracking() {
        return instant(() -> {
            betweenLaunchTracker = new TurretTracker(turretHoldPosition, turretHoldPosition);
            trackingBetweenLaunches = true;
            launchLog.note(autoTimer.seconds(), "TRACKING_START", String.format(Locale.US,
                            "pipeline=%d;turret=%.3f", startSidePipeline, turretHoldPosition),
                    flywheelSetpointRpm, robot.getFlywheelRpm());
        });
    }

    /**
     * Park pose for the park-timeout failsafe: this mode's park end pose, which follows the
     * chosen ParkPosition.
     */
    private Pose parkPose() {
        return autoMode == AutoMode.SECONDARY
                ? secondaryFlower2toParkRight : primaryFlower2IntaketoParkRight;
    }

    /** A fresh, valid Limelight result from the alliance pipeline (reads the Limelight). */
    private boolean allianceTargetVisible() {
        robot.selectLimelightPipeline(startSidePipeline);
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

                // start -> flower 1 staging, then drop the wedge (only if launch 1 confirmed
                // the robot empty)
                follow(follower, primaryStarttoFlower1Staging()),
                collectWedgeDown(),

                // flower 1 staging -> intake with the intake running (only if confirmed empty)
                collectIntake(),
                followIntoFlower(primaryFlower1StagingtoFlower1Intake(), "flower 1"),

                waitMs(1_500),

                // back to flower 1 staging: wedge back up and intake off
                follow(follower, primaryFlower1IntaketoFlower1Staging()),
                wedge(true),
                instant(() -> intakeOn = false),

                // hive check (AUTO_HIVE_CHECK_ENABLED): if goal 1 is still in its original
                // position, go back to the start, launch at goal 1 and park; otherwise flower 2.
                hiveCheck(),
                conditional(() -> hiveNotTipped, returnToGoal1Routine(), flower2Routine())
        );
    }

    /**
     * PRIMARY after the goal 1 check, normal case (goal 1 tipped up, not seen, or the check is
     * off): cross to flower 2, launch 2, collect flower 2, launch 3, park.
     */
    private Command flower2Routine() {
        return sequential(
                // flower 1 staging -> flower 2: the robot ends up backwards, so turn the turret
                // to REVERSE while driving, then launch 2 (turret reverse)
                instant(() -> {
                    flywheelSetpointRpm = FAR_FLYWHEEL_RPM;
                    turretHoldPosition = TurretDirection.REVERSE.servoPosition();
                }),
                follow(follower, primaryFlower1StagingtoFlower2()),
                waitForArrival(primaryFlower1StagingtoFlower2, 4.0, 3.0),
                launch(SHOTS, TurretDirection.REVERSE),

                // flower 2 -> flower 2 staging: wait until actually there before dropping the
                // wedge / intaking (only if launch 2 confirmed the robot empty)
                follow(follower, primaryFlower2toFlower2Staging()),
                waitForArrival(primaryFlower2toFlower2Staging, 1.5, 2.0),
                collectWedgeDown(),
                //instant(() -> intakeOn = true),
                followIntoFlower(primaryFlower2StagingtoFlower2Intake(), "flower 2"),
                launch(SHOTS, TurretDirection.REVERSE, true), // last launch: flywheel off after

                // park (left or right, chosen in INIT). The wedge only goes up once the robot is
                // moving away on the park path, so it can't jam under the flower.
                instant(() -> intakeOn = false),
                instant(() -> routineAtPath7 = true),
                parallel(
                        followToPark(primaryFlower2IntaketoParkRight(),
                                primaryFlower2IntaketoParkRight, "flower 2 to park",
                                Constants.AUTO_PARK_FOLLOW_TIMEOUT_MS),
                        sequential(waitMs(AUTO_PARK_WEDGE_UP_DELAY_MS), wedge(true))
                ),
                instant(() -> turretHoldPosition = Constants.TURRET_HOLD_POSITION)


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
     * PRIMARY hive check at flower 1 staging (only if AUTO_HIVE_CHECK_ENABLED): the robot holds
     * still for up to AUTO_HIVE_CHECK_SEC while the Limelight looks at goal 1 on the start-side
     * pipeline (turret where launch 1 left it). A fresh, valid result with at least
     * AUTO_HIVE_CHECK_MIN_TAGS tags means goal 1 is still in its original position (not tipped
     * up): hiveNotTipped. No such result in time means tipped up, or it couldn't tell, and the
     * routine carries on to flower 2 as before. Logged as HIVE_CHECK_START / HIVE_CHECK_END.
     */
    private Command hiveCheck() {
        return sequential(
                instant(() -> {
                    hiveNotTipped = false;
                    if (!Constants.AUTO_HIVE_CHECK_ENABLED) return;
                    hiveCheckRunning = true;
                    hiveCheckStartSec = autoTimer.seconds();
                    hiveCheckMaxTags = 0;
                    launchLog.note(hiveCheckStartSec, "HIVE_CHECK_START", String.format(
                                    Locale.US, "pipeline=%d;min_tags=%d;window_s=%.1f",
                                    startSidePipeline, Constants.AUTO_HIVE_CHECK_MIN_TAGS,
                                    Constants.AUTO_HIVE_CHECK_SEC),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                }),
                waitUntil(() -> {
                    if (!hiveCheckRunning) return true;
                    int tags = goal1TagsSeen();
                    hiveCheckMaxTags = Math.max(hiveCheckMaxTags, tags);
                    if (tags >= Constants.AUTO_HIVE_CHECK_MIN_TAGS) hiveNotTipped = true;
                    return hiveNotTipped
                            || autoTimer.seconds() - hiveCheckStartSec >= Constants.AUTO_HIVE_CHECK_SEC;
                }),
                instant(() -> {
                    if (!hiveCheckRunning) return;
                    hiveCheckRunning = false;
                    double nowSec = autoTimer.seconds();
                    hiveCheckResult = hiveNotTipped ? "NOT TIPPED: back to goal 1"
                            : "TIPPED or not seen: on to flower 2";
                    Pose here = follower.pose();
                    launchLog.note(nowSec, "HIVE_CHECK_END", String.format(Locale.US,
                                    "result=%s;waited_s=%.2f;max_tags=%d;x=%.1f;y=%.1f",
                                    hiveNotTipped ? "NOT_TIPPED" : "TIPPED_OR_NOT_SEEN",
                                    nowSec - hiveCheckStartSec, hiveCheckMaxTags,
                                    here.x(), here.y()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                })
        );
    }

    /**
     * Tags in a fresh, valid Limelight result from the start-side pipeline (goal 1's tags), or 0.
     * Reads the Limelight.
     */
    private int goal1TagsSeen() {
        robot.selectLimelightPipeline(startSidePipeline);
        robot.refreshLimelightResult();
        LLResult result = robot.getLatestLimelightResult();
        if (result == null || !result.isValid()
                || result.getPipelineIndex() != robot.getSelectedVisionPipeline()
                || result.getStaleness() > Constants.TURRET_MAX_VISION_AGE_MS) {
            return 0;
        }
        java.util.List<?> tags = result.getFiducialResults();
        return tags == null ? 0 : tags.size();
    }

    /**
     * PRIMARY when the hive check found goal 1 still in its original position: drive from
     * flower 1 staging back to the start, launch the flower 1 balls at goal 1 (turret FORWARD,
     * the last launch), then park. Flower 2 is skipped.
     */
    private Command returnToGoal1Routine() {
        return sequential(
                instant(() -> returningToGoal1 = true),
                follow(follower, primaryFlower1StagingtoStart()),
                waitForArrival(primaryFlower1StagingtoStart, 1.5, 3.0),
                launch(SHOTS, TurretDirection.FORWARD, true), // last launch: flywheel off after

                // park (left or right, chosen in INIT)
                instant(() -> routineAtPath7 = true),
                followToPark(primaryStarttoPark(), primaryStarttoPark, "start to park",
                        Constants.AUTO_PARK_FROM_START_FOLLOW_TIMEOUT_MS)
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
                launchLog.note(autoTimer.seconds(), "COLLECT_SKIPPED", "intake stays off",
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
                        launchLog.note(autoTimer.seconds(), "COLLECT_SKIPPED",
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

    /**
     * Drive into a flower without pushing forever: the path's own overrides
     * (flowerIntakeModifiers) let it complete against the flower; as a safety net the follow
     * is cut off after FLOWER_INTAKE_FOLLOW_TIMEOUT_MS. Either way the robot then holds
     * where it actually is, so it stops pushing toward an end pose it can't reach. Logged as
     * FLOWER_INTAKE_END (timed_out, distance to the end pose, x/y).
     */
    private Command followIntoFlower(Path path, String name) {
        final double[] startSec = new double[1];
        return sequential(
                instant(() -> startSec[0] = autoTimer.seconds()),
                race(follow(follower, path), waitMs(Constants.FLOWER_INTAKE_FOLLOW_TIMEOUT_MS)),
                instant(() -> {
                    boolean timedOut = follower.following();
                    Pose here = follower.pose();
                    double nowSec = autoTimer.seconds();
                    launchLog.note(nowSec, "FLOWER_INTAKE_END", String.format(Locale.US,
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

    /**
     * Like waitForArrival, but also waits until the heading is within headingToleranceDeg of the
     * target's (e.g. after a path that turns the robot around). Gives up after timeoutSeconds.
     */
    private Command waitForArrivalAndHeading(Pose target, double tolerance,
                                             double headingToleranceDeg, double timeoutSeconds) {
        return waitUntilOrTimeout(() -> {
            Pose current = follower.pose();
            double headingErrorDeg = Math.abs(Math.toDegrees(
                    AngleUnit.normalizeRadians(current.heading() - target.heading())));
            return Math.hypot(current.x() - target.x(), current.y() - target.y()) < tolerance
                    && headingErrorDeg < headingToleranceDeg;
        }, timeoutSeconds);
    }

    private Command waitForArrival(Pose target, double tolerance, double timeoutSeconds) {
        return waitUntilOrTimeout(() -> {
            Pose current = follower.pose();
            return Math.hypot(current.x() - target.x(), current.y() - target.y()) < tolerance;
        }, timeoutSeconds);
    }

    /**
     * One AutoLauncher launch: swing the turret to the direction, aim, launch up to count balls.
     * Finishes when the launcher does (all shots, out of balls, stuck or LAUNCH_TIMEOUT_SEC); the
     * flywheel keeps spinning and the turret holds the launch direction afterwards.
     */
    private Command launch(int count, TurretDirection direction) {
        return launch(count, direction, false);
    }

    /**
     * @param lastLaunch true for the routine's final launch: afterwards the flywheel turns off
     *                   and the turret returns to TURRET_HOLD_POSITION (nothing left to launch)
     */
    private Command launch(int count, TurretDirection direction, boolean lastLaunch) {
        return launch(count, direction, lastLaunch, false);
    }

    /**
     * @param fromTracking true when the turret is already tracking the start-side goal
     *                     ({@link #startTracking()}): the launch aims with the start-side
     *                     pipeline from where the turret points now, instead of swinging to the
     *                     direction first (the direction is then only where the turret returns if
     *                     the Limelight stops sending). Tracking between launches stops here.
     */
    private Command launch(int count, TurretDirection direction, boolean lastLaunch,
                           boolean fromTracking) {
        final int[] retriesLeft = new int[1];
        // Balls still expected: the robot holds at most `count`, so a retry only needs to find
        // the ones not launched yet; launching those confirms it empty.
        final int[] ballsLeft = new int[1];
        // Shots fired by this launch's earlier attempts, handed to a retry (AutoLauncher) so its
        // intake jam-clear doesn't take an empty robot for a jam.
        final int[] shotsFired = new int[1];
        return sequential(
                instant(() -> {
                    intakeOn = false; // the launcher runs the intake itself
                    launchNumber++;
                    Pose here = follower.pose();
                    headingMonitor.log(autoTimer.seconds(), "LAUNCH_HEADING",
                            String.format(Locale.US, "launch=%d;direction=%s;x=%.1f;y=%.1f",
                                    launchNumber, direction, here.x(), here.y()));
                    retriesLeft[0] = Constants.AUTO_LAUNCH_EMPTY_RETRIES;
                    ballsLeft[0] = count;
                    shotsFired[0] = 0;
                    trackingBetweenLaunches = false;
                    launcher.start(count, flywheelSetpointRpm, LAUNCH_TIMEOUT_SEC, direction,
                            launchPipeline(direction, fromTracking),
                            fromTracking ? robot.getTurretPosition() : Double.NaN);
                }),
                // Possession safety: if the launch ended without confirming the robot empty
                // (STUCK, TIMEOUT, or out of balls with an intake jam not cleared), launch again
                // (AUTO_LAUNCH_EMPTY_RETRIES times, time allowing) for the balls not launched yet.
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
                            Constants.AUTO_LAUNCH_RETRY_TIMEOUT_SEC, direction,
                            launchPipeline(direction, fromTracking),
                            fromTracking ? robot.getTurretPosition() : Double.NaN,
                            shotsFired[0]);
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
                    if (lastLaunch) {
                        // Nothing left to launch: flywheel off, turret back to forward.
                        flywheelOn = false;
                        launcher.stop(false);
                        turretHoldPosition = Constants.TURRET_HOLD_POSITION;
                    } else {
                        launcher.stop(true); // keep the flywheel spinning for the next launch
                        turretHoldPosition = fromTracking ? robot.getTurretPosition()
                                : direction.servoPosition();
                    }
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
            // gamepad1 d-pad up/down: park timeout; left/right: park position (if enabled).
            boolean dpadUpWas = false, dpadDownWas = false;
            boolean dpadLeftWas = false, dpadRightWas = false;
            // gamepad2 (SECONDARY): d-pad up/down wait before park, Y skip flower.
            boolean gp2UpWas = false, gp2DownWas = false, gp2YWas = false;
            while (opModeInInit()) {
                if (gamepad2.dpad_up && !gp2UpWas) parkWaitSec += Constants.AUTO_PARK_WAIT_STEP_SEC;
                if (gamepad2.dpad_down && !gp2DownWas) {
                    parkWaitSec -= Constants.AUTO_PARK_WAIT_STEP_SEC;
                }
                parkWaitSec = Math.max(0, Math.min(Constants.AUTO_PARK_WAIT_MAX_SEC, parkWaitSec));
                if (gamepad2.y && !gp2YWas) skipFlower = !skipFlower;
                gp2UpWas = gamepad2.dpad_up;
                gp2DownWas = gamepad2.dpad_down;
                gp2YWas = gamepad2.y;
                if (gamepad1.dpad_up && !dpadUpWas) {
                    parkTimeoutSec += Constants.AUTO_PARK_TIMEOUT_STEP_SEC;
                }
                if (gamepad1.dpad_down && !dpadDownWas) {
                    parkTimeoutSec -= Constants.AUTO_PARK_TIMEOUT_STEP_SEC;
                }
                parkTimeoutSec = Math.max(Constants.AUTO_PARK_TIMEOUT_MIN_SEC,
                        Math.min(Constants.AUTO_PARK_TIMEOUT_MAX_SEC, parkTimeoutSec));
                if (Constants.AUTO_PARK_POSITION_SELECT_ENABLED) {
                    if (gamepad1.dpad_left && !dpadLeftWas) parkPosition = ParkPosition.LEFT;
                    if (gamepad1.dpad_right && !dpadRightWas) parkPosition = ParkPosition.RIGHT;
                }
                dpadUpWas = gamepad1.dpad_up;
                dpadDownWas = gamepad1.dpad_down;
                dpadLeftWas = gamepad1.dpad_left;
                dpadRightWas = gamepad1.dpad_right;
                // Auto uses the side pipelines (only the tags we aim at); TeleOp keeps 8 / 9.
                robot.selectLimelightPipeline(robot.getStartSidePipeline());
                robot.lights.showAlliance(robot.isRedAlliance());
                AutoMode mode = modeFor(robot.isRedAlliance(), robot.isAudienceStart());
                telemetry.addData("Limelight pipelines", "forward %d, reversed %d",
                        robot.getStartSidePipeline(), robot.getOppositeSidePipeline());
                telemetry.addData("Alliance", robot.isRedAlliance() ? "RED" : "BLUE");
                telemetry.addData("Starting side", robot.getStartPositionName());
                telemetry.addData("Auto mode", mode);
                // The Pinpoint calibrates its IMU at INIT (robot must be still). 2026-11-30: the
                // IMU had turned 4.6 deg by START in the one run where Pinpoint and IMU then
                // disagreed by up to 46 deg.
                double initTurnDeg = Math.abs(Math.toDegrees(robot.readImuYawRadians()));
                if (initTurnDeg > Constants.AUTO_INIT_TURNED_WARN_DEG) {
                    telemetry.addLine(String.format(Locale.US, "!! Robot turned %.1f deg since "
                            + "INIT. If it was moving when INIT was pressed, press INIT again "
                            + "with it still (the Pinpoint calibrates at INIT) !!", initTurnDeg));
                }
                telemetry.addLine(mode == AutoMode.PRIMARY
                        ? "PRIMARY: full path routine (hive already tipped up)"
                        : "SECONDARY: wait for Limelight target, launch 4, collect flower 2, "
                        + "launch, park.");
                telemetry.addData("Park timeout", "%.0f s (gp1 d-pad up/down)", parkTimeoutSec);
                if (Constants.AUTO_PARK_POSITION_SELECT_ENABLED) {
                    telemetry.addData("Park position", "%s (gp1 d-pad left/right)",
                            parkPosition);
                }
                if (mode == AutoMode.PRIMARY) {
                    telemetry.addData("Hive check", Constants.AUTO_HIVE_CHECK_ENABLED
                            ? "ON (goal 1 not tipped: back to start, launch, park)" : "OFF");
                } else {
                    telemetry.addData("Flower 2", "%s (gp2 Y)",
                            skipFlower ? "SKIPPED (launch preloads, then park)" : "Not Skipped");
                    telemetry.addData("Wait before park", "%.0f s (gp2 d-pad up/down)%s",
                            parkWaitSec, parkWaitSec >= parkTimeoutSec
                                    ? " - longer than the park timeout, which will cut it" : "");
                }
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            started = true;
            autoMode = modeFor(robot.isRedAlliance(), robot.isAudienceStart());
            startSidePipeline = robot.getStartSidePipeline();
            oppositeSidePipeline = robot.getOppositeSidePipeline();
            robot.selectLimelightPipeline(startSidePipeline);

            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            launchLog = new LaunchLog(AppUtil.ROBOT_DATA_DIR, "fullauto_" + stamp);
            launcher = new AutoLauncher(robot, launchLog);

            buildPoses(robot.isRedAlliance(), autoMode);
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
            launchLog.note(0, "AUTO_MODE", String.format(Locale.US, "mode=%s;alliance=%s;"
                            + "start_side=%s;park_timeout_s=%.0f;park=%s;hive_check=%b;"
                            + "skip_flower=%b;park_wait_s=%.0f", autoMode,
                    robot.isRedAlliance() ? "RED" : "BLUE", robot.getStartPositionName(),
                    parkTimeoutSec, parkPosition,
                    autoMode == AutoMode.PRIMARY && Constants.AUTO_HIVE_CHECK_ENABLED,
                    autoMode == AutoMode.SECONDARY && skipFlower,
                    autoMode == AutoMode.SECONDARY ? parkWaitSec : 0),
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

                // Park timeout failsafe (both modes), unless the park path already started.
                if (!failsafeTriggered && !routineAtPath7 && nowSec >= parkTimeoutSec) {
                    failsafeTriggered = true;
                    launchLog.note(nowSec, "FAILSAFE", String.format(Locale.US,
                                    "park_timeout_s=%.0f;launch_running=%b;"
                                            + "waiting_for_target=%b;x=%.1f;y=%.1f",
                                    parkTimeoutSec, !launcher.isFinished(), waitingForTarget,
                                    follower.pose().x(), follower.pose().y()),
                            flywheelSetpointRpm, robot.getFlywheelRpm());
                    Scheduler.reset();
                    if (!launcher.isFinished()) launcher.stop(true);
                    waitingForTarget = false;
                    trackingBetweenLaunches = false; // turret holds while parking
                    waitingBeforePark = false;
                    intakeOn = false;
                    robot.setFlowerWedgePosition(Constants.FLOWER_WEDGE_UP);
                    Pose park = parkPose();
                    Pose here = follower.pose();
                    schedule(follow(follower, Paths.line(here, park).linear(here, park)));
                }

                follower.update();
                updateHeading(nowSec);
                // Odometry aim for launches (AutoLauncher picks the goal for the robot's half).
                launcher.setFieldPose(follower.pose().x(), follower.pose().y(), fusedHeadingRad);
                Scheduler.execute();
                updateMechanisms(nowSec, dtSec);

                // Heading for the TeleOp handoff, relative to the start pose (IMU-backed).
                if (Double.isFinite(fusedHeadingRad)) {
                    handoffHeadingRad = AngleUnit.normalizeRadians(
                            fusedHeadingRad - start.heading());
                }
                // Field position for the handoff: only from a healthy Pinpoint read.
                Pose loopPose = follower.pose();
                if (robot.isPinpointReady() && AutoHandoff.isValidFieldPosition(
                        loopPose.x(), loopPose.y())) {
                    handoffX = loopPose.x();
                    handoffY = loopPose.y();
                }

                telemetry.addData("Time(s)", String.format(Locale.US, "%.1f", nowSec));
                telemetry.addData("Auto mode", "%s (%s %s)", autoMode,
                        robot.isRedAlliance() ? "RED" : "BLUE", robot.getStartPositionName());
                if (waitingForTarget) {
                    telemetry.addData("Waiting for Limelight target", "%.1f s",
                            nowSec - targetWaitStartSec);
                }
                if (waitingBeforePark) {
                    telemetry.addData("Waiting before park", "%.1f / %.0f s",
                            nowSec - parkWaitStartSec, parkWaitSec);
                }
                if (hiveCheckRunning) {
                    telemetry.addData("Hive check", "%.1f s, most tags seen %d",
                            nowSec - hiveCheckStartSec, hiveCheckMaxTags);
                } else if (hiveCheckResult != null) {
                    telemetry.addData("Hive check", hiveCheckResult);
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
                if (launchLog.getError() != null) {
                    telemetry.addData("!! Log error", launchLog.getError());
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
                        robot.isFlowerWedgeUp(), handoffX, handoffY, fusedHeadingRad);
                // heading_log.csv: how auto ended and exactly what was handed to TeleOp.
                String reason = failsafeTriggered
                        ? String.format(Locale.US, "park timeout at %.0f s (drove to park %s)",
                        parkTimeoutSec, parkPosition)
                        : autoMode == AutoMode.SECONDARY
                        ? (waitingForTarget ? "secondary: never saw a target (no launch, no park)"
                        : routineAtPath7 ? "secondary: launched, park path started"
                        : secondaryDriving ? "secondary: launched, stopped while driving"
                        : "secondary: stopped during the launch")
                        : routineAtPath7 && returningToGoal1
                        ? "hive not tipped: launched at goal 1, park path started"
                        : returningToGoal1 ? "hive not tipped: stopped before the park path"
                        : routineAtPath7 ? "park path (routine reached primaryFlower2IntaketoParkRight)"
                        : "stopped mid-routine (driver stop or 30 s timer)";
                double pedroHeading = Double.NaN;
                String where = "";
                if (follower != null) {
                    Pose here = follower.pose();
                    pedroHeading = here.heading();
                    where = String.format(Locale.US, ";x=%.1f;y=%.1f;handoff_x=%.1f;handoff_y=%.1f",
                            here.x(), here.y(), handoffX, handoffY);
                }
                headingMonitor.log(autoTimer.seconds(), "AUTO_END", pedroHeading,
                        robot.readImuYawRadians(), fusedHeadingRad, String.format(Locale.US,
                                "reason=%s;handoff_deg=%.1f (start-relative);"
                                        + "start_deg=%.1f;pinpoint=[%s];turret=%.3f;"
                                        + "wedge=%s%s",
                                reason, Math.toDegrees(handoffHeadingRad),
                                start == null ? Double.NaN : Math.toDegrees(start.heading()),
                                headingMonitor.getLossSummary(), robot.getTurretPosition(),
                                robot.isFlowerWedgeUp() ? "UP" : "DOWN", where));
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

        // Between launches: flywheel at its setpoint, turret held (or tracking the start-side
        // goal, startTracking()), intake loads to the beam.
        robot.setFlywheelRpm(flywheelOn ? flywheelSetpointRpm : 0);
        double flywheelRpm = robot.getFlywheelRpm();
        if (trackingBetweenLaunches && betweenLaunchTracker != null) {
            robot.selectLimelightPipeline(startSidePipeline);
            robot.refreshLimelightResult();
            LLResult vision = robot.getLatestLimelightResult();
            boolean receiving = TurretTracker.isLimelightReceiving(vision);
            boolean targetVisible = false;
            // Odometry aim (TURRET_ODOMETRY_AIM_ENABLED): aim from the field position; the
            // Limelight corrects it when it sees the goal.
            boolean odometry = false;
            if (Constants.TURRET_ODOMETRY_AIM_ENABLED) {
                if (betweenLaunchFieldAim == null) {
                    betweenLaunchFieldAim = new FieldAim(robot.isRedAlliance());
                }
                Pose here = follower.pose();
                betweenLaunchFieldAim.update(here.x(), here.y(), fusedHeadingRad);
                odometry = betweenLaunchFieldAim.isValid();
            }
            betweenLaunchTracker.setFieldAim(odometry,
                    odometry ? betweenLaunchFieldAim.getBearingDeg() : Double.NaN,
                    odometry ? betweenLaunchFieldAim.getGoalId() : -1);
            if (!receiving && !odometry) {
                robot.setTurretPosition(betweenLaunchTracker.limelightLost());
            } else {
                targetVisible = receiving && vision.isValid()
                        && vision.getPipelineIndex() == robot.getSelectedVisionPipeline()
                        && vision.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
                robot.setTurretPosition(betweenLaunchTracker.update(fusedHeadingRad,
                        targetVisible, targetVisible ? vision.getTx() : Double.NaN,
                        vision != null ? vision.getControlHubTimeStampNanos() : Long.MIN_VALUE,
                        0, dtSec));
            }
            visionLog.vision(launchLog, nowSec, vision, robot.getSelectedVisionPipeline(),
                    receiving, targetVisible, robot.getTurretPosition(),
                    "BETWEEN_" + betweenLaunchTracker.getState(), flywheelSetpointRpm,
                    flywheelRpm);
        } else {
            // Command changes only (the servo has no feedback: this is where it was told to go).
            visionLog.turretCommand(launchLog, nowSec, robot.getTurretPosition(),
                    turretHoldPosition, "hold", flywheelSetpointRpm, flywheelRpm);
            robot.setTurretPosition(turretHoldPosition);
            // Not aiming, but log whether the Limelight is returning data and what it sees on
            // the selected pipeline (target_visible uses the same test as tracking).
            robot.refreshLimelightResult();
            LLResult vision = robot.getLatestLimelightResult();
            boolean receiving = TurretTracker.isLimelightReceiving(vision);
            boolean targetVisible = receiving && vision.isValid()
                    && vision.getPipelineIndex() == robot.getSelectedVisionPipeline()
                    && vision.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
            visionLog.vision(launchLog, nowSec, vision, robot.getSelectedVisionPipeline(),
                    receiving, targetVisible, robot.getTurretPosition(), "HOLD",
                    flywheelSetpointRpm, flywheelRpm);
        }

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

    /**
     * Poses from auto-paths/Primary-Auto-Path.pp.json, written in blue coordinates; for red they
     * are mirrored (pose()).
     */
    private void buildPoses(boolean red, AutoMode mode) {
        // Park spots (blue coordinates, 2026-12-02): RIGHT (132, 20), LEFT (132, 51). The robot
        // parks facing the way it started the match: SECONDARY starts at 90 deg, PRIMARY at -90.
        double parkYPos = parkPosition == ParkPosition.LEFT ? 51 : 20;
        Pose parkZone = pose(132, parkYPos, 90, red);
        Pose primaryParkZone = pose(132, parkYPos, -90, red);

        // SECONDARY poses (2026-12-02, blue coordinates, mirrored for red). The park end is
        // parkZone, so the INIT left/right choice still applies.
        secondaryStart = pose(Constants.SECONDARY_START_X, Constants.SECONDARY_START_Y,
                Constants.SECONDARY_START_HEADING_DEG, red);
        secondaryStarttoPullForwardRotate = pose(82.5, 22, 90, red);
        secondaryFlower2StagingStart = pose(82.5, 22, 270, red);
        secondaryFlower2Staging = pose(94.5, 22, 270, red);
        secondaryFlower2IntakeStart = pose(94.5, 22, 270, red);
        secondaryFlower2Intake = pose(94.5, 13, 270, red);
        secondaryFlower2toParkRightStart = pose(94.5, 13, 270, red);
        secondaryFlower2toParkRight = parkZone;
        // Skip flower: park straight from the pull-forward spot (both face 90 deg, no turn).
        secondaryPullForwardtoParkStart = secondaryStarttoPullForwardRotate;
        secondaryPullForwardtoPark = parkZone;

        // PRIMARY poses: auto-paths/Primary-Auto-Path.pp.json (2026-12-02, blue coordinates,
        // mirrored for red). The park end is primaryParkZone (start heading, no turn to park).
        primaryStart = pose(Constants.PRIMARY_START_X, Constants.PRIMARY_START_Y,
                Constants.PRIMARY_START_HEADING_DEG, red);
        // The follower starts here; the TeleOp handoff heading is relative to it.
        start = mode == AutoMode.SECONDARY ? secondaryStart : primaryStart;
        primaryStarttoFlower1Staging = pose(118, 94.75, 0, red);
        primaryFlower1StagingtoFlower1IntakeStart = pose(118, 94.75, 0, red);
        primaryFlower1StagingtoFlower1Intake = pose(128, 94.75, 0, red);
        primaryFlower1IntaketoFlower1StagingStart = pose(128, 94.75, 0, red);
        primaryFlower1IntaketoFlower1Staging = pose(118, 94.75, 0, red);
        primaryFlower1StagingtoFlower2Start = pose(118, 94.75, 0, red);
        primaryFlower1StagingtoFlower2 = pose(94.5, 13, -90, red);
        primaryFlower1StagingtoFlower2Control1 = pose(124.352, 72.3508, 0, red);
        primaryFlower2toFlower2StagingStart = pose(94.5, 13, -90, red);
        primaryFlower2toFlower2Staging = pose(94.5, 24, -90, red);
        primaryFlower2StagingtoFlower2IntakeStart = pose(94.5, 24, -90, red);
        primaryFlower2StagingtoFlower2Intake = pose(94.5, 13, -90, red);
        primaryFlower2IntaketoParkRightStart = pose(94.5, 13, -90, red);
        primaryFlower2IntaketoParkRight = primaryParkZone;

        // Hive check, not tipped (not in the .pp.json files yet): straight lines from flower 1
        // staging back to the start, and from the start to the park pose.
        primaryFlower1StagingtoStartStart = primaryFlower1IntaketoFlower1Staging;
        primaryFlower1StagingtoStart = primaryStart;
        primaryStarttoParkStart = primaryStart;
        primaryStarttoPark = primaryParkZone;
    }

    public Path primaryStarttoFlower1Staging() {
        return Paths.line(primaryStart, primaryStarttoFlower1Staging)
                .linear(primaryStart, primaryStarttoFlower1Staging);
    }

    public Path secondaryStarttoPullForwardRotate() {
        return Paths.line(secondaryStart, secondaryStarttoPullForwardRotate)
                .linear(secondaryStart, secondaryStarttoPullForwardRotate);
    }

    public Path secondaryFlower2Staging() {
        return Paths.line(secondaryFlower2StagingStart, secondaryFlower2Staging)
                .linear(secondaryFlower2StagingStart, secondaryFlower2Staging);
    }

    /** Skip flower: the pull-forward spot straight to the park pose. */
    public Path secondaryPullForwardtoPark() {
        return Paths.line(secondaryPullForwardtoParkStart, secondaryPullForwardtoPark)
                .linear(secondaryPullForwardtoParkStart, secondaryPullForwardtoPark);
    }

    /** Into flower 2 with the soft end used for flower intakes (flowerIntakeModifiers). */
    public Path secondaryFlower2Intake() {
        return Paths.line(secondaryFlower2IntakeStart, secondaryFlower2Intake)
                .linear(secondaryFlower2IntakeStart, secondaryFlower2Intake)
                .with(flowerIntakeModifiers());
    }

    public Path secondaryFlower2toParkRight() {
        return Paths.line(secondaryFlower2toParkRightStart, secondaryFlower2toParkRight)
                .linear(secondaryFlower2toParkRightStart, secondaryFlower2toParkRight);
    }

    public Path primaryFlower1StagingtoFlower1Intake() {
        return Paths.line(primaryFlower1StagingtoFlower1IntakeStart, primaryFlower1StagingtoFlower1Intake)
                .linear(primaryFlower1StagingtoFlower1IntakeStart, primaryFlower1StagingtoFlower1Intake)
                .with(flowerIntakeModifiers());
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

    public Path primaryFlower1IntaketoFlower1Staging() {
        return Paths.line(primaryFlower1IntaketoFlower1StagingStart, primaryFlower1IntaketoFlower1Staging)
                .linear(primaryFlower1IntaketoFlower1StagingStart, primaryFlower1IntaketoFlower1Staging);
    }

    public Path primaryFlower1StagingtoFlower2() {
        return Paths.curve(primaryFlower1StagingtoFlower2Start, primaryFlower1StagingtoFlower2Control1,
                        primaryFlower1StagingtoFlower2)
                .linear(primaryFlower1StagingtoFlower2Start, primaryFlower1StagingtoFlower2);
    }

    public Path primaryFlower2toFlower2Staging() {
        return Paths.line(primaryFlower2toFlower2StagingStart, primaryFlower2toFlower2Staging)
                .linear(primaryFlower2toFlower2StagingStart, primaryFlower2toFlower2Staging);
    }

    public Path primaryFlower2StagingtoFlower2Intake() {
        return Paths.line(primaryFlower2StagingtoFlower2IntakeStart, primaryFlower2StagingtoFlower2Intake)
                .linear(primaryFlower2StagingtoFlower2IntakeStart, primaryFlower2StagingtoFlower2Intake)
                .with(flowerIntakeModifiers());
    }

    public Path primaryFlower2IntaketoParkRight() {
        return Paths.line(primaryFlower2IntaketoParkRightStart, primaryFlower2IntaketoParkRight)
                .linear(primaryFlower2IntaketoParkRightStart, primaryFlower2IntaketoParkRight);
    }

    public Path primaryFlower1StagingtoStart() {
        return Paths.line(primaryFlower1StagingtoStartStart, primaryFlower1StagingtoStart)
                .linear(primaryFlower1StagingtoStartStart, primaryFlower1StagingtoStart);
    }

    public Path primaryStarttoPark() {
        return Paths.line(primaryStarttoParkStart, primaryStarttoPark)
                .linear(primaryStarttoParkStart, primaryStarttoPark);
    }
}
