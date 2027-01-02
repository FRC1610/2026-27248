package org.firstinspires.ftc.teamcode.launcher;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.RobotHardware;
import org.firstinspires.ftc.teamcode.logging.LaunchLog;
import org.firstinspires.ftc.teamcode.logging.VisionLog;
import org.firstinspires.ftc.teamcode.turret.FieldAim;
import org.firstinspires.ftc.teamcode.turret.TurretDirection;
import org.firstinspires.ftc.teamcode.turret.TurretTracker;
import com.qualcomm.hardware.limelightvision.LLResult;

import java.util.Locale;

/**
 * Reusable launch sequence for autonomous OpModes: aim the turret, then the same
 * {@link LaunchSequence} as Main 2026 (one ball at a time, wait for flywheel recovery, intake
 * nudge, stuck-ball recovery), driving the turret, flywheel, uptake and intake through
 * {@link RobotHardware}.
 *
 * <p>Non-blocking, so the OpMode keeps running its own loop (driving, telemetry, ...):
 * <pre>
 *   AutoLauncher launcher = new AutoLauncher(robot, launchLog);   // launchLog may be null
 *   launcher.start(4, LaunchTuning.FLYWHEEL_RPM, 15.0);           // turret starts FORWARD
 *   launcher.start(4, LaunchTuning.FLYWHEEL_RPM, 15.0, TurretDirection.REVERSE); // or REVERSE
 *   while (opModeIsActive() &amp;&amp; !launcher.isFinished()) {
 *       launcher.update(nowSec, dtSec, pinpointHeadingRad);   // NaN heading is fine
 *       ...
 *   }
 *   launcher.stop(false); // uptake and intake off; flywheel off (true = keep it spinning)
 * </pre>
 *
 * <p>Steps after {@link #start}:
 * <ol>
 *   <li><b>Swing:</b> the turret moves to the start direction (FORWARD unless given); vision is
 *       ignored for the estimated swing and settling time. The flywheel
 *       spins up meanwhile.
 *   <li><b>Aim:</b> turret tracking (Limelight tx + Pinpoint heading assist) runs until it is
 *       within AUTO_AIM_TOLERANCE_DEG of the target, or AUTO_AIM_TIMEOUT_SEC passes (then it launches from where it points).
 *       If the Limelight stops sending data, the turret returns to the start direction.
 *   <li><b>Launch:</b> tracking continues while the balls are fed.
 * </ol>
 *
 * <p>The launch finishes ({@link #isFinished()}) when:
 * <ul>
 *   <li>{@link Result#DONE}: the requested number of shots was detected and then the beam saw
 *       no further ball for AUTO_EMPTY_CONFIRM_SEC while loading (any ball that turned up was
 *       launched too), so the robot is confirmed empty ({@link #isConfirmedEmpty()});
 *   <li>{@link Result#OUT_OF_BALLS}: the sequence loaded (intake + uptake) for
 *       AUTO_NO_BALL_TIMEOUT_SEC without the beam seeing another ball, so the robot is empty
 *       (also right at the start if no ball is loaded), unless intake jam-clear pulses fired
 *       during that wait: then a ball is probably still jammed, and it is not confirmed empty;
 *   <li>{@link Result#STUCK}: a ball stayed stuck after all stuck-ball retries;
 *   <li>{@link Result#TIMEOUT}: the time limit given to {@link #start} passed (once the
 *       requested shots are counted, the empty check still gets its full AUTO_EMPTY_CONFIRM_SEC
 *       plus AUTO_EMPTY_CONFIRM_GRACE_SEC, even past the limit).
 * </ul>
 * When it finishes, the uptake and intake stop; the turret stays where it is and the flywheel
 * keeps its setpoint until {@link #stop}. Spinning the flywheel up earlier (e.g. while driving)
 * with robot.setFlywheelRpm saves time.
 */
public class AutoLauncher {
    public enum Result {
        /** Not started, or {@link #stop} was called before it finished. */
        NOT_STARTED,
        RUNNING,
        DONE,
        OUT_OF_BALLS,
        STUCK,
        TIMEOUT
    }

    private final RobotHardware robot;
    /** Optional CSV logging of every loop (null = no log). */
    private final LaunchLog launchLog;
    /** VISION rows (what the Limelight returned) while aiming; see VisionLog. */
    private final VisionLog visionLog = new VisionLog(Constants.AUTO_VISION_LOG_INTERVAL_SEC);

    private LaunchSequence sequence;
    private TurretTracker tracker;
    private TurretDirection direction = TurretDirection.FORWARD;
    /** Turret servo position the launch starts from (the direction's, unless given). */
    private double startPosition = TurretDirection.FORWARD.servoPosition();
    /** Limelight pipeline for this launch; -1 = the alliance's all-tags pipeline. */
    private int pipeline = -1;
    private Result result = Result.NOT_STARTED;
    private int maxShots;
    private double flywheelRpm;
    private double timeoutSec;
    private double elapsedSec;
    private double swingSec;
    /** Time since the first update of this launch (elapsedSec includes the loop before it). */
    private double swingElapsedSec;
    /**
     * Odometry aim (Constants.TURRET_ODOMETRY_AIM_ENABLED): the robot's field pose from
     * {@link #setFieldPose}, NaN until given. Picks the goal for the robot's half of the field.
     */
    private double fieldX = Double.NaN;
    private double fieldY = Double.NaN;
    private double fieldHeadingRad = Double.NaN;
    private FieldAim fieldAim;
    /** This launch started aimed from odometry (not the TurretDirection). */
    private boolean startFromOdometry;
    private double aimSec;
    private boolean aimed;
    /** New Limelight frames in a row within AUTO_AIM_TOLERANCE_DEG. */
    private int onTargetFrames;
    private long lastAimFrameNanos;
    private double loadingSec;
    /** maxShots reached: now making sure no ball is left (AUTO_EMPTY_CONFIRM_SEC). */
    private boolean confirmingEmpty;
    /** elapsedSec when confirmingEmpty started. */
    private double confirmStartSec;
    /**
     * Shots already fired by earlier attempts of this launch (a retry): counted toward the
     * robot's capacity, so the intake jam-clear doesn't take an empty robot for a jam.
     */
    private int shotsAlreadyFired;
    /** The launch ended with the robot confirmed empty (DONE after confirming, or OUT_OF_BALLS). */
    private boolean confirmedEmpty;
    /** OUT_OF_BALLS right after intake jam-clear pulses that freed nothing (not empty). */
    private boolean intakeJamUnresolved;
    private LaunchSequence.State state = LaunchSequence.State.IDLE;
    private double intakePower = 0;
    private double actualRpm = 0;
    // Logging (LaunchLog events).
    private int launchCount = 0;
    private boolean startLogged;
    private boolean swingLogged;
    private boolean wasWaitingForBall;
    private TurretTracker.State lastTurretState;
    private double lastNowSec = 0;

    public AutoLauncher(RobotHardware robot, LaunchLog launchLog) {
        this.robot = robot;
        this.launchLog = launchLog;
    }

    /** Starts a launch with the turret starting FORWARD. */
    public void start(int maxShots, double flywheelRpm, double timeoutSec) {
        start(maxShots, flywheelRpm, timeoutSec, TurretDirection.FORWARD);
    }

    /**
     * Starts a launch. Can be called again later for another volley.
     *
     * @param maxShots    shots to fire before finishing (finishes earlier if the robot is empty)
     * @param flywheelRpm flywheel setpoint while launching (e.g. LaunchTuning.FLYWHEEL_RPM)
     * @param timeoutSec  longest time for the whole launch, swing and spin-up included
     * @param direction   turret starting direction (null = FORWARD)
     */
    public void start(int maxShots, double flywheelRpm, double timeoutSec,
                      TurretDirection direction) {
        start(maxShots, flywheelRpm, timeoutSec, direction, -1);
    }

    /**
     * Starts a launch aiming with a given Limelight pipeline (e.g. a side pipeline with only the
     * target cell's tags, RobotHardware.sidePipeline); -1 = the alliance's all-tags pipeline.
     */
    public void start(int maxShots, double flywheelRpm, double timeoutSec,
                      TurretDirection direction, int pipeline) {
        start(maxShots, flywheelRpm, timeoutSec, direction, pipeline, Double.NaN);
    }

    /**
     * Starts a launch with the turret starting at a given servo position instead of the
     * direction's (e.g. where tracking already has it aimed, so there is no swing back). The
     * direction is still where the turret returns if the Limelight stops sending. NaN = the
     * direction's position.
     */
    public void start(int maxShots, double flywheelRpm, double timeoutSec,
                      TurretDirection direction, int pipeline, double turretStartPosition) {
        start(maxShots, flywheelRpm, timeoutSec, direction, pipeline, turretStartPosition, 0);
    }

    /**
     * A retry of a launch: shotsAlreadyFired shots were fired by the earlier attempts, so with
     * that many already counted toward Constants.LAUNCH_BALL_CAPACITY the intake jam-clear
     * doesn't fire on an empty robot (which made a retry end OUT_OF_BALLS "intake jam", never
     * confirmed empty, 2026-12-03).
     */
    public void start(int maxShots, double flywheelRpm, double timeoutSec,
                      TurretDirection direction, int pipeline, double turretStartPosition,
                      int shotsAlreadyFired) {
        this.shotsAlreadyFired = Math.max(0, shotsAlreadyFired);
        this.pipeline = pipeline;
        selectPipeline(); // switch now, so the Limelight is ready by the end of the swing
        this.maxShots = maxShots;
        this.flywheelRpm = flywheelRpm;
        this.timeoutSec = timeoutSec;
        this.direction = direction == null ? TurretDirection.FORWARD : direction;
        double startPosition = Double.isFinite(turretStartPosition) ? turretStartPosition
                : this.direction.servoPosition();
        // Odometry aim: unless told where to start (from tracking), swing straight to where the
        // field position says the goal is (the equivalent angle nearest the direction's).
        startFromOdometry = false;
        updateFieldAim();
        if (!Double.isFinite(turretStartPosition) && fieldAim != null && fieldAim.isValid()) {
            double odometryStart = TurretTracker.reachablePosition(fieldAim.getBearingDeg(),
                    this.direction.angleDeg);
            if (Double.isFinite(odometryStart)) {
                startPosition = odometryStart;
                startFromOdometry = true;
            }
        }
        this.startPosition = startPosition;
        // Time for the servo to get there from its last commanded position, before vision is used.
        double swingDeg = Math.abs(TurretTracker.positionToAngle(startPosition)
                - TurretTracker.positionToAngle(robot.getTurretPosition()));
        swingSec = Double.isFinite(swingDeg)
                ? swingDeg / Constants.TURRET_SWING_SPEED_DEG_PER_SEC : 0;
        // Also let it settle: a frame taken mid-swing "corrects" an aim that was already right
        // (2027-01-02: pulled ~9 deg off just before the first ball).
        if (swingDeg > Constants.TURRET_TX_DEADBAND_DEG) {
            swingSec += Constants.TURRET_VISION_SETTLE_SEC;
        }
        tracker = new TurretTracker(startPosition, this.direction.servoPosition());
        robot.setTurretPosition(startPosition);
        sequence = new LaunchSequence(robot.isBallAtUptake());
        sequence.setShotsBeforeBurst(this.shotsAlreadyFired);
        elapsedSec = 0;
        confirmStartSec = 0;
        aimSec = 0;
        aimed = false;
        swingElapsedSec = 0;
        onTargetFrames = 0;
        lastAimFrameNanos = Long.MIN_VALUE;
        loadingSec = 0;
        confirmingEmpty = false;
        confirmedEmpty = false;
        intakeJamUnresolved = false;
        intakePower = 0;
        state = LaunchSequence.State.IDLE;
        result = maxShots > 0 ? Result.RUNNING : Result.DONE;
        launchCount++;
        startLogged = false;
        swingLogged = false;
        wasWaitingForBall = false;
        lastTurretState = null;
    }

    /**
     * Odometry aim: the robot's field pose (Pedro field coordinates: in, in, rad). Call every
     * loop, including before {@link #start}; NaN values (or never calling it) leave the turret
     * on Limelight-only tracking.
     */
    public void setFieldPose(double xIn, double yIn, double headingRad) {
        fieldX = xIn;
        fieldY = yIn;
        fieldHeadingRad = headingRad;
    }

    /** Updates fieldAim from the last field pose (null / invalid when odometry aim is off). */
    private void updateFieldAim() {
        if (!Constants.TURRET_ODOMETRY_AIM_ENABLED) {
            fieldAim = null;
            return;
        }
        if (fieldAim == null) fieldAim = new FieldAim(robot.isRedAlliance());
        fieldAim.update(fieldX, fieldY, fieldHeadingRad);
    }

    /** {@link #update(double, double, double)} without a heading (no Pinpoint assist). */
    public Result update(double nowSec, double dtSec) {
        return update(nowSec, dtSec, Double.NaN);
    }

    /**
     * Runs one step; call every loop until {@link #isFinished()}.
     *
     * @param nowSec     OpMode time (s), for the log
     * @param dtSec      seconds since the previous loop
     * @param headingRad Pinpoint heading (rad, CCW+) for the turret's heading assist; NaN if
     *                   unavailable
     * @return the current result ({@link Result#RUNNING} until finished)
     */
    public Result update(double nowSec, double dtSec, double headingRad) {
        if (result != Result.RUNNING) return result;
        elapsedSec += dtSec;
        if (startLogged) swingElapsedSec += dtSec; // not the loop before the swing was commanded
        lastNowSec = nowSec;
        if (!startLogged) {
            startLogged = true;
            note(nowSec, "LAUNCH_START", String.format(Locale.US,
                    "launch=%d;direction=%s;pipeline=%d;max_shots=%d;rpm=%.0f;timeout_s=%.1f;"
                            + "swing_s=%.2f;ball_at_beam=%b;aim_timeout_s=%.1f;"
                            + "no_ball_timeout_s=%.1f;shots_already_fired=%d;start_from=%s;"
                            + "odom_goal=%s;odom_bearing_deg=%.1f;odom_dist_in=%.1f",
                    launchCount, direction, pipeline, maxShots, flywheelRpm, timeoutSec,
                    swingSec,
                    robot.isBallAtUptake(), Constants.AUTO_AIM_TIMEOUT_SEC,
                    Constants.AUTO_NO_BALL_TIMEOUT_SEC, shotsAlreadyFired,
                    startFromOdometry ? "ODOMETRY" : "DIRECTION",
                    fieldAim == null ? "OFF" : fieldAim.getGoalName(),
                    fieldAim == null ? Double.NaN : fieldAim.getBearingDeg(),
                    fieldAim == null ? Double.NaN : fieldAim.getDistanceIn()));
        }

        // ---- Turret: swing to the start direction, then track ----
        boolean swingDone = swingElapsedSec >= swingSec;
        if (!swingDone) {
            robot.setTurretPosition(startPosition);
            // Vision isn't used during the swing, but log what the Limelight returns anyway.
            robot.refreshLimelightResult();
            LLResult vision = robot.getLatestLimelightResult();
            visionLog.vision(launchLog, nowSec, vision, robot.getSelectedVisionPipeline(),
                    TurretTracker.isLimelightReceiving(vision), false,
                    robot.getTurretPosition(), "SWINGING", flywheelRpm, actualRpm);
        } else {
            selectPipeline();
            robot.refreshLimelightResult();
            LLResult vision = robot.getLatestLimelightResult();
            boolean receiving = TurretTracker.isLimelightReceiving(vision);
            boolean targetVisible = false;
            updateFieldAim();
            boolean odometry = fieldAim != null && fieldAim.isValid();
            tracker.setFieldAim(odometry, odometry ? fieldAim.getBearingDeg() : Double.NaN,
                    odometry ? fieldAim.getGoalId() : -1);
            if (!receiving && !odometry) {
                robot.setTurretPosition(tracker.limelightLost());
            } else {
                // With odometry aim, a Limelight that isn't sending just means no correction.
                targetVisible = receiving && vision.isValid()
                        && vision.getPipelineIndex() == robot.getSelectedVisionPipeline()
                        && vision.getStaleness() <= Constants.TURRET_MAX_VISION_AGE_MS;
                robot.setTurretPosition(tracker.update(headingRad, targetVisible,
                        targetVisible ? vision.getTx() : Double.NaN,
                        vision != null ? vision.getControlHubTimeStampNanos() : Long.MIN_VALUE,
                        0, dtSec));
            }
            visionLog.vision(launchLog, nowSec, vision, robot.getSelectedVisionPipeline(),
                    receiving, targetVisible, robot.getTurretPosition(),
                    String.valueOf(tracker.getState()), flywheelRpm, actualRpm);
            if (!swingLogged) {
                swingLogged = true;
                note(nowSec, "SWING_DONE", String.format(Locale.US, "elapsed_s=%.2f",
                        elapsedSec));
            }
            TurretTracker.State turretState = tracker.getState();
            if (turretState != lastTurretState) {
                note(nowSec, "TURRET", lastTurretState + "->" + turretState + ";pos="
                        + String.format(Locale.US, "%.3f", robot.getTurretPosition()));
                lastTurretState = turretState;
            }
            if (!aimed) {
                aimSec += dtSec;
                if (!targetVisible) {
                    onTargetFrames = 0;
                } else if (vision.getControlHubTimeStampNanos() != lastAimFrameNanos) {
                    lastAimFrameNanos = vision.getControlHubTimeStampNanos();
                    onTargetFrames = Math.abs(vision.getTx()) <= Constants.AUTO_AIM_TOLERANCE_DEG
                            ? onTargetFrames + 1 : 0;
                }
                boolean locked = turretState == TurretTracker.State.TRACKING
                        && onTargetFrames >= Constants.AUTO_AIM_FRAMES;
                aimed = locked || aimSec > Constants.AUTO_AIM_TIMEOUT_SEC;
                if (aimed) {
                    note(nowSec, "AIMED", String.format(Locale.US,
                            "%s;aim_s=%.2f;turret_pos=%.3f;tx=%.2f",
                            locked ? "locked" : "aim timeout", aimSec,
                            robot.getTurretPosition(),
                            targetVisible ? vision.getTx() : Double.NaN));
                }
            }
        }

        // ---- Flywheel and launch sequence (feeding only once aimed) ----
        robot.setFlywheelRpm(flywheelRpm);
        actualRpm = robot.getFlywheelRpm();
        boolean beamBlocked = robot.isBallAtUptake();
        state = sequence.update(beamBlocked, aimed, false, flywheelRpm, actualRpm, dtSec);
        if (aimed) {
            intakePower = applyState(state);
        } else {
            stopFeed();
        }

        // Out of balls: loading with nothing reaching the beam (and nothing already inside).
        boolean waitingForBall = aimed && state == LaunchSequence.State.LOADING
                && !beamBlocked && !sequence.isBallPending();
        if (waitingForBall && !wasWaitingForBall) {
            note(nowSec, "WAIT_NEXT_BALL", String.format(Locale.US,
                    "shots=%d/%d;timeout_s=%.2f", sequence.getShots(), maxShots,
                    Constants.AUTO_NO_BALL_TIMEOUT_SEC));
        } else if (!waitingForBall && wasWaitingForBall) {
            note(nowSec, "NEXT_BALL", String.format(Locale.US, "waited_s=%.2f;state=%s",
                    loadingSec, state));
        }
        wasWaitingForBall = waitingForBall;
        loadingSec = waitingForBall ? loadingSec + dtSec : 0;

        // Requested shots counted: don't trust the count alone (a false dip or two balls
        // counted as one). Keep loading; any ball that still turns up is launched too.
        if (!confirmingEmpty && sequence.getShots() >= maxShots) {
            confirmingEmpty = true;
            confirmStartSec = elapsedSec;
            note(nowSec, "CONFIRM_EMPTY", String.format(Locale.US,
                    "shots=%d/%d;confirm_s=%.2f", sequence.getShots(), maxShots,
                    Constants.AUTO_EMPTY_CONFIRM_SEC));
        }
        if (confirmingEmpty && loadingSec > Constants.AUTO_EMPTY_CONFIRM_SEC) {
            result = Result.DONE;
            confirmedEmpty = true;
        } else if (state == LaunchSequence.State.STUCK) {
            result = Result.STUCK;
        } else if (loadingSec > Constants.AUTO_NO_BALL_TIMEOUT_SEC) {
            result = Result.OUT_OF_BALLS;
            // Intake jam-clear pulses fired during this wait and no ball came: more likely a ball
            // still jammed in the intake than an empty robot (2026-11-30: 3 launches ended
            // "empty" this way, then the next launch fired 6). Not empty: the caller retries and
            // the possession guard skips collecting.
            intakeJamUnresolved = sequence.getIntakeUnjamsThisBall() > 0;
            confirmedEmpty = !intakeJamUnresolved;
        } else if (elapsedSec > timeoutSec && elapsedSec > confirmDeadlineSec()) {
            result = Result.TIMEOUT;
        }

        if (launchLog != null) {
            launchLog.update(nowSec, sequence, state, aimed, beamBlocked, flywheelRpm, actualRpm,
                    robot.getUptakeRpm(), intakePower, robot.getBatteryVolts(),
                    robot.getFlywheelPidfScale());
        }
        if (result != Result.RUNNING) {
            stopFeed();
            note(nowSec, "LAUNCH_END", String.format(Locale.US,
                    "launch=%d;result=%s;shots=%d/%d;confirmed_empty=%b;elapsed_s=%.2f;"
                            + "waited_for_ball_s=%.2f;unjams=%d;nudges=%d;intake_unjams=%d;"
                            + "intake_jam_unresolved=%b;turret=%s",
                    launchCount, result, sequence.getShots(), maxShots, confirmedEmpty,
                    elapsedSec, loadingSec, sequence.getUnjams(), sequence.getNudges(),
                    sequence.getIntakeUnjams(), intakeJamUnresolved, tracker.getState()));
            if (launchLog != null) launchLog.endBurst(nowSec, flywheelRpm, actualRpm);
        }
        return result;
    }

    /**
     * Elapsed time (s) the empty check may run to even past timeoutSec: once all the requested
     * shots are counted, the AUTO_EMPTY_CONFIRM_SEC check gets its full time (plus
     * AUTO_EMPTY_CONFIRM_GRACE_SEC) instead of being cut off by the launch timeout (2026-12-03:
     * two launches fired 4/4 about 8.4 s in and ended TIMEOUT, not confirmed empty, so the
     * possession guard skipped flower 2). -Infinity while not confirming (no extension).
     */
    private double confirmDeadlineSec() {
        return confirmingEmpty
                ? confirmStartSec + Constants.AUTO_EMPTY_CONFIRM_SEC
                + Constants.AUTO_EMPTY_CONFIRM_GRACE_SEC
                : Double.NEGATIVE_INFINITY;
    }

    /** Switches the Limelight to this launch's pipeline (or the alliance default). */
    private void selectPipeline() {
        if (pipeline >= 0) {
            robot.selectLimelightPipeline(pipeline);
        } else {
            robot.selectAllianceLimelightPipeline();
        }
    }

    /** Limelight pipeline of the current/last launch (-1 = alliance all-tags). */
    public int getPipeline() {
        return pipeline;
    }

    private void note(double nowSec, String name, String detail) {
        if (launchLog != null) launchLog.note(nowSec, name, detail, flywheelRpm, actualRpm);
    }

    /**
     * Stops the launch (if still running) and the uptake and intake. The turret stays where it
     * is.
     *
     * @param keepFlywheel true to leave the flywheel at the launch RPM (e.g. another volley
     *                     soon), false to turn it off
     */
    public void stop(boolean keepFlywheel) {
        if (result == Result.RUNNING) {
            result = Result.NOT_STARTED;
            note(lastNowSec, "LAUNCH_ABORT", String.format(Locale.US,
                    "launch=%d;shots=%d/%d;elapsed_s=%.2f;state=%s", launchCount,
                    getShots(), maxShots, elapsedSec, state));
            if (launchLog != null) launchLog.endBurst(lastNowSec, flywheelRpm, actualRpm);
        }
        stopFeed();
        robot.setFlywheelRpm(keepFlywheel ? flywheelRpm : 0);
    }

    private void stopFeed() {
        robot.setUptakePower(0);
        robot.setIntakePower(0);
        intakePower = 0;
    }

    /**
     * Drives the uptake and intake for a LaunchSequence state, as Main 2026 does while launch is
     * held with no driver intake input. Returns the intake power commanded.
     */
    private double applyState(LaunchSequence.State state) {
        double feedRpm = Constants.UPTAKE_MAX_RPM
                * Math.max(0, Math.min(100, LaunchTuning.UPTAKE_FEED_PERCENT)) / 100.0;
        double loadRpm = Constants.UPTAKE_MAX_RPM
                * Math.max(0, Math.min(100, LaunchTuning.UPTAKE_LOAD_PERCENT)) / 100.0;
        double nudge = sequence.isIntakeNudging() ? LaunchTuning.NUDGE_INTAKE_POWER : 0;
        double intake = 0;
        switch (state) {
            case LOADING:
                robot.setUptakeLoadRpm(loadRpm);
                intake = sequence.isIntakeReversing() ? sequence.getIntakeUnjamPower()
                        : LaunchTuning.LAUNCH_INTAKE_POWER;
                break;
            case FEEDING:
                robot.setUptakeRpm(feedRpm);
                intake = nudge;
                break;
            case REVERSING:
                robot.setUptakePower(LaunchTuning.UNJAM_POWER);
                break;
            case PUSHING:
                robot.setUptakePower(LaunchTuning.STUCK_PUSH_POWER);
                intake = nudge;
                break;
            default: // IDLE, HOLDING, WAITING, SETTLING, STUCK
                robot.setUptakePower(0);
                break;
        }
        robot.setIntakePower(intake);
        return intake;
    }

    /** True once the launch has finished (any result other than RUNNING after start). */
    public boolean isFinished() {
        return result != Result.RUNNING;
    }

    public Result getResult() {
        return result;
    }

    /** Shots detected in the current/last launch. */
    public int getShots() {
        return sequence == null ? 0 : sequence.getShots();
    }

    public int getMaxShots() {
        return maxShots;
    }

    /** LaunchSequence state from the last update (for telemetry). */
    public LaunchSequence.State getState() {
        return state;
    }

    /** Turret starting direction of the current/last launch. */
    public TurretDirection getDirection() {
        return direction;
    }

    /** "SWINGING", "AIMING" or the TurretTracker state (for telemetry). */
    public String getTurretStatus() {
        if (tracker == null) return "-";
        if (result == Result.RUNNING && swingElapsedSec < swingSec) return "SWINGING";
        if (result == Result.RUNNING && !aimed) return "AIMING (" + tracker.getState() + ")";
        return String.valueOf(tracker.getState());
    }

    /** Feeding has started (turret aimed or aim timed out). */
    public boolean isAimed() {
        return aimed;
    }

    /** The launch command is active this loop (for the lights: police lights while launching). */
    public boolean isLaunching() {
        return result == Result.RUNNING && aimed;
    }

    public double getFlywheelSetpointRpm() {
        return flywheelRpm;
    }

    /** Flywheel RPM read in the last update. */
    public double getFlywheelActualRpm() {
        return actualRpm;
    }

    /**
     * True if the launch ended with the robot confirmed empty: the beam saw no ball while
     * loading for AUTO_EMPTY_CONFIRM_SEC after the last requested shot (DONE), or for
     * AUTO_NO_BALL_TIMEOUT_SEC (OUT_OF_BALLS) with no intake jam-clear pulse during that wait.
     * False after STUCK, TIMEOUT, an abort, or OUT_OF_BALLS after jam-clear pulses that freed
     * nothing ({@link #isIntakeJamUnresolved()}): balls may still be in the robot.
     */
    public boolean isConfirmedEmpty() {
        return confirmedEmpty;
    }

    /** The launch ended OUT_OF_BALLS right after intake jam-clear pulses that freed nothing. */
    public boolean isIntakeJamUnresolved() {
        return intakeJamUnresolved;
    }

    /** Short summary for telemetry, e.g. "DONE 4/4 empty" or "STUCK 2/4". */
    public String getSummary() {
        return result + " " + getShots() + "/" + maxShots + (confirmedEmpty ? " empty" : "")
                + (intakeJamUnresolved ? " (intake jam)" : "")
                + (result == Result.RUNNING && confirmingEmpty ? " (confirming empty)" : "");
    }
}
