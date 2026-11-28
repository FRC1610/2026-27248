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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.RobotHardware;
import org.firstinspires.ftc.teamcode.LaunchSequence;
import org.firstinspires.ftc.teamcode.TurretTracker;

import java.util.Locale;
import java.util.function.BooleanSupplier;

/// TODO: add more comments i rushed this and didn't add many

@SuppressWarnings("unused")
@Autonomous(name = "Full Auto", group = "Autonomous")
public class FullAuto extends LinearOpMode {
    /** Once this time is reached the auto will abandon what it's doing to go to the end point */
    private static final double AUTO_END_SEC = 27.0;

    /** Amount of shots that should be shot */
    private static final int SHOTS = 4;
    /** How long to wait for shooting until we abandon it. */
    private static final double SHOOT_TIMEOUT_SEC = 7.0;

    private static final double SHOT_STALL_SEC = 3.0;

    private static final double FAR_FLYWHEEL_RPM = Constants.FLYWHEEL_DEFAULT_RPM;

    private static final double TURRET_SEARCH_ANGLE_DEG = 180.0;
    private static final double TURRET_LOCK_TIMEOUT_SEC = 1.5;
    private static final double TURRET_SETTLE_MS = 300;

    private static final double WEDGE_MOVE_MS = 400;
    private static final double INTAKE_DWELL_MS = 1_000;

    private final RobotHardware robot = new RobotHardware();
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private LaunchSequence shootSequence;
    private TurretTracker turretTracker;
    private final ElapsedTime autoTimer = new ElapsedTime();

    private boolean flywheelOn = false;
    private double flywheelSetpointRpm = Constants.FLYWHEEL_DEFAULT_RPM;
    private boolean shootRequested = false;
    private boolean intakeOn = false;
    private boolean turretTrackingOn = true;
    private int shotsAtStart = 0;
    private boolean routineAtPath7 = false;
    private boolean failsafeTriggered = false;

    private Pose start, point1, point2Start, point2, point3Start, point3, point4Start, point4, point4Control1, point5Start, point5, point6Start, point6, point7Start, point7;
    private double turretSearchAngleDeg = TURRET_SEARCH_ANGLE_DEG;

    public Command autoRoutine() {
        return sequential(
                // shoot the preloaded balls before moving
                lockOnAndShoot(SHOTS),

                // path 1, then drop the wedge
                follow(follower, path1()),
                wedge(false),

                // path 2 with the intake running
                instant(() -> intakeOn = true),
                follow(follower, path2()),

                // path 3: wedge back up and intake off
                wedge(true),
                follow(follower, path3()),
                instant(() -> intakeOn = false),

                // path 4: the robot ends up backwards, so swing the turret around to find the hive while driving, then shoot
                instant(() -> {
                    flywheelSetpointRpm = FAR_FLYWHEEL_RPM;
                    startTurretSearch();
                }),
                follow(follower, path4()),
                lockOnAndShoot(SHOTS),

                // path 5, drop the wedge, path 6 with the intake running for a bit
                follow(follower, path5()),
                wedge(false),
                instant(() -> intakeOn = true),
                follow(follower, path6()),
                waitMs(INTAKE_DWELL_MS),

                // stop the intake and shoot (the shoot sequence runs the intake itself as needed)
                instant(() -> intakeOn = false),
                lockOnAndShoot(SHOTS),

                // back to path 5, wedge up, then park with path 7
                follow(follower, path5()),
                wedge(true),
                instant(() -> routineAtPath7 = true),
                follow(follower, path7())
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

    @SuppressWarnings("SameParameterValue")
    private Command lockOnAndShoot(int count) {
        return sequential(
                waitUntilOrTimeout(() -> turretTracker.getState() == TurretTracker.State.TRACKING, TURRET_LOCK_TIMEOUT_SEC),
                waitMs(TURRET_SETTLE_MS),
                shoot(count)
        );
    }

    private Command shoot(int count) {
        final double[] lastProgressSec = new double[1];
        final int[] lastShots = new int[1];
        return sequential(
                instant(() -> {
                    shotsAtStart = shootSequence.getShots();
                    lastShots[0] = shotsAtStart;
                    lastProgressSec[0] = autoTimer.seconds();
                    shootRequested = true;
                }),
                waitUntilOrTimeout(() -> {
                    int shots = shootSequence.getShots();
                    if (shots != lastShots[0]) {
                        lastShots[0] = shots;
                        lastProgressSec[0] = autoTimer.seconds();
                    }
                    return shots - shotsAtStart >= count
                            || autoTimer.seconds() - lastProgressSec[0] >= SHOT_STALL_SEC;
                }, SHOOT_TIMEOUT_SEC),
                instant(() -> shootRequested = false)
        );
    }

    private void startTurretSearch() {
        turretTrackingOn = true;
        turretTracker = new TurretTracker(TurretTracker.angleToPosition(turretSearchAngleDeg));
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        try {
            robot.init(hardwareMap);
            follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);

            robot.setFlowerWedgePosition(Constants.FLOWER_WEDGE_UP);
            robot.setTurretPosition(Constants.TURRET_HOLD_POSITION);
            turretTracker = new TurretTracker(Constants.TURRET_HOLD_POSITION);
            shootSequence = new LaunchSequence(robot.isBallAtUptake());

            while (opModeInInit()) {
                robot.selectAllianceLimelightPipeline();
                robot.lights.showAlliance(robot.isRedAlliance());
                telemetry.addData("Alliance", robot.isRedAlliance() ? "RED" : "BLUE");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;

            buildPoses(robot.isRedAlliance());
            follower.setPose(start);
            follower.update();

            autoTimer.reset();
            double lastLoopSec = autoTimer.seconds();
            flywheelOn = true; // spin up while the turret locks on
            schedule(autoRoutine());

            while (opModeIsActive()) {
                double nowSec = autoTimer.seconds();
                double dtSec = nowSec - lastLoopSec;
                lastLoopSec = nowSec;

                // failsafe
                if (!failsafeTriggered && !routineAtPath7 && nowSec >= AUTO_END_SEC) {
                    failsafeTriggered = true;
                    Scheduler.reset();
                    shootRequested = false;
                    intakeOn = false;
                    robot.setFlowerWedgePosition(Constants.FLOWER_WEDGE_UP);
                    Pose here = follower.pose();
                    schedule(follow(follower, Paths.line(here, point7).linear(here, point7)));
                }

                follower.update();
                Scheduler.execute();
                updateMechanisms(dtSec);

                telemetry.addData("Time(s)", String.format(Locale.US, "%.1f", nowSec));
                if (failsafeTriggered) telemetry.addLine("!! FAILSAFE ACTIVATED !!");
                telemetry.addData("Shots", shootSequence.getShots());
                telemetry.addData("Shoot state", shootSequence.getState());
                telemetry.addData("Turret", turretTracker.getState());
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
            robot.stopMechanisms();
            robot.stopVision();
        }
    }

    private void updateMechanisms(double dtSec) {
        robot.selectAllianceLimelightPipeline();
        robot.refreshLimelightResult();
        LLResult vision = robot.getLatestLimelightResult();

        // flywheel
        robot.setFlywheelRpm(flywheelOn ? flywheelSetpointRpm : 0);
        double flywheelRpm = robot.getFlywheelRpm();

        // turret. only heading changes matter to the tracker
        if (turretTrackingOn && !TurretTracker.isLimelightReceiving(vision)) {
            robot.setTurretPosition(turretTracker.limelightLost());
        } else if (turretTrackingOn) {
            boolean targetVisible = vision.isValid()
                    && vision.getPipelineIndex() == robot.getSelectedVisionPipeline()
                    && vision.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
            robot.setTurretPosition(turretTracker.update(
                    follower.pose().heading(),
                    targetVisible,
                    targetVisible ? vision.getTx() : Double.NaN,
                    vision.getControlHubTimeStampNanos(),
                    0, dtSec)
            );
        } else {
            robot.setTurretPosition(Constants.TURRET_HOLD_POSITION);
        }

        // shooting and loading
        boolean ballPresent = robot.isBallAtUptake();
        boolean shootActive = shootRequested && flywheelOn;
        double driverIntakePower = intakeOn ? 1.0 : 0.0;
        double indexerTargetRpm = Constants.UPTAKE_MAX_RPM * Constants.UPTAKE_DEFAULT_SPEED_PERCENT / 100.0;
        double indexerLoadRpm = Constants.UPTAKE_MAX_RPM * Constants.UPTAKE_LOAD_SPEED_PERCENT / 100.0;

        LaunchSequence.State shootState = shootSequence.update(ballPresent, shootActive,
                driverIntakePower > 0,
                flywheelOn ? flywheelSetpointRpm : 0,
                flywheelRpm, dtSec
        );

        double intakePower;
        switch (shootState) {
            case LOADING:
                robot.setUptakeLoadRpm(indexerLoadRpm);
                intakePower = shootActive ? Constants.SHOOT_INTAKE_POWER : driverIntakePower;
                break;
            case FEEDING:
                robot.setUptakeRpm(indexerTargetRpm);
                intakePower = shootSequence.isIntakeNudging() ? Constants.SHOOT_NUDGE_INTAKE_POWER : 0;
                break;
            case REVERSING:
                robot.setUptakePower(Constants.UPTAKE_UNJAM_POWER);
                intakePower = 0;
                break;
            case PUSHING:
                robot.setUptakePower(Constants.UPTAKE_STUCK_PUSH_POWER);
                intakePower = shootSequence.isIntakeNudging() ? Constants.SHOOT_NUDGE_INTAKE_POWER : 0;
                break;
            case WAITING:
            case SETTLING:
            case STUCK:
                robot.setUptakePower(0);
                intakePower = 0;
                break;
            case HOLDING:
            case IDLE:
            default:
                robot.setUptakePower(0);
                intakePower = driverIntakePower;
                break;
        }
        robot.setIntakePower(intakePower);
    }
    
    private Pose pose(double x, double y, double headingDegrees, boolean red) {
        return red
                ? poseFactory.of(144 - x, 144 - y, AngleUnit.normalizeDegrees(headingDegrees + 180))
                : poseFactory.of(x, y, headingDegrees);
    }
    
    private void buildPoses(boolean red) {
        start = pose(83.2372, 132.6357, -90, red);
        point1 = pose(117.8534, 94.2833, 0, red);
        point2Start = pose(117.8534, 94.2833, 0, red);
        point2 = pose(132.6663, 94.3124, 0, red);
        point3 = pose(118.1094, 94.3457, 0, red);
        point3Start = pose(132.6663, 94.3124, 0, red);
        point3 = pose(118.1094, 94.3457, 0, red);
        point4Start = pose(118.1094, 94.3457, 0, red);
        point4 = pose(94.4022, 11.6843, -90, red);
        point4Control1 = pose(137.629, 63.8705, 0, red);
        point5Start = pose(94.4022, 11.6843, -90, red);
        point5 = pose(94.4163, 24.375, -90, red);
        point6Start = pose(94.4163, 24.375, -90, red);
        point6 = pose(94.434, 11.8336, -90, red);
        point7Start = pose(94.434, 11.8336, -90, red);
        point7 = pose(132.924, 21.2809, 180, red);
        turretSearchAngleDeg = TURRET_SEARCH_ANGLE_DEG;
        //turretSearchAngleDeg = red ? -TURRET_SEARCH_ANGLE_DEG : TURRET_SEARCH_ANGLE_DEG;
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
