package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.launcher.LaunchOnTheMove;
import org.firstinspires.ftc.teamcode.launcher.LaunchTuning;

/**
 * Keeps the turret (with the Limelight mounted on it) pointed at the selected AprilTag target.
 * Pure logic, no hardware: call {@link #update} once per loop and send the returned position to
 * the turret servo.
 *
 * <p>All angles are robot-relative turret angles in degrees, counter-clockwise positive, with 0
 * at TURRET_FORWARD_POSITION.
 *
 * <ul>
 *   <li><b>Vision:</b> tx is the turret's aim error (the camera turns with the turret; tx &gt; 0 =
 *       turret too far left). A fraction of it (TURRET_VISION_GAIN) is corrected, but only once
 *       per new Limelight frame and only after the turret should have finished the previous
 *       correction (travel time + TURRET_VISION_SETTLE_SEC). Without this, the same tx (which
 *       doesn't change until the servo has moved and a new frame arrives) was re-applied every
 *       loop and drove the turret to its limit.
 *   <li><b>Pinpoint assist:</b> each loop the robot's heading change is subtracted from the aim,
 *       so the turret keeps pointing the same way on the field while the robot turns, including
 *       while the target is out of view. The Limelight then only corrects what is left.
 *   <li><b>Wrap-around:</b> the aim is moved to whichever equivalent angle (+/-360) the turret
 *       can reach, closest to where it is. When the target passes one end of the turret's travel,
 *       the turret swings around to the other end. If the target is in the unreachable gap, the
 *       turret waits at the end the target will come around to while the robot keeps turning, and
 *       the Limelight picks up the track when it comes into view.
 *   <li><b>Manual override:</b> a stick input turns the turret directly; the new direction is
 *       then held on the field. Pushing the stick past a limit for TURRET_MANUAL_WRAP_DWELL_SEC
 *       swings the turret around to the other end and keeps going the same way, the same as when
 *       the robot spins in place.
 *   <li><b>Search</b> (optional input to {@link #update}): a second stick that turns the turret
 *       like the manual override, but only until a target is seen. It then stops working until
 *       the target has been out of view for TURRET_TARGET_LOST_TIMEOUT_SEC, the Limelight stops
 *       sending data, or a new tracker is made (tracking toggled off and on). Used to find the
 *       goal when the robot is sitting sideways to it.
 *   <li><b>Launch on the move</b> (LOTM_ENABLED, only with {@link #setTranslation} and a known
 *       goal distance): the robot's sideways motion is added each loop so the aim keeps
 *       following the goal while the robot drives or is pushed (the Pinpoint assist above only
 *       covers turning). The turret is also aimed ahead of the goal by
 *       asin(v_sideways / LOTM_BALL_SPEED_IPS), so the ball, which keeps the robot's velocity,
 *       still goes in. Range change toward/away from the goal is not corrected.
 * </ul>
 *
 * <p>{@link #getAimAngleDeg()} is the estimated goal direction; the turret is commanded to the
 * goal direction plus {@link #getLeadDeg()}.
 *
 * <p><b>Odometry aim</b> ({@link #setFieldAim}, each loop before {@link #update}): the goal
 * direction comes from the robot's field position (FieldAim) plus a correction (the field
 * bias). The Limelight, when it sees the target, adjusts the bias instead of the aim, and so do
 * the manual and search sticks; the bias stays when the target leaves view, so it keeps covering
 * odometry error, and it resets when the goal changes (midline crossed). The turret never waits
 * for a target, holds or goes home: with no target in view it aims from odometry (ODOMETRY).
 *
 * <p>Without odometry aim, until a target has been seen (or the turret moved manually) the
 * turret holds its starting position. The servo has no position feedback, so the last
 * commanded angle is used as the turret's angle.
 */
public class TurretTracker {
    public enum State {
        /** No target seen yet: holding the starting position. */
        WAITING_FOR_TARGET,
        /** Following a fresh Limelight target (correcting, or waiting for the turret to settle). */
        TRACKING,
        /** Target not visible: holding the last field direction using the Pinpoint. */
        HOLDING,
        /** Swinging to the other end after passing a limit; vision ignored until it settles. */
        SWINGING,
        /** Target out of the turret's reach: waiting at the end where it will reappear. */
        WAITING_AT_LIMIT,
        /** Operator is turning the turret with the stick. */
        MANUAL,
        /** Limelight not sending data: back at the home position, waiting for it to return. */
        LIMELIGHT_LOST,
        /** No target in view: aiming from the field position plus the last correction. */
        ODOMETRY
    }

    private final double minAngleDeg;
    private final double maxAngleDeg;
    /** Servo position limelightLost() returns to (TURRET_HOLD_POSITION unless given). */
    private final double homePosition;

    private double commandedDeg;
    private double aimDeg;
    private boolean hasAim = false;
    private double lastHeadingDeg = Double.NaN;
    /** Time left before the Limelight is trusted again after a correction or swing (s). */
    private double visionHoldoffSec = 0;
    /** Control Hub timestamp of the last Limelight frame seen, to use each frame only once. */
    private long lastFrameStampNanos = Long.MIN_VALUE;
    /** True from a big swing (wrap) until its holdoff runs out. */
    private boolean swinging = false;
    private State state = State.WAITING_FOR_TARGET;
    // Launch on the move: robot velocity (robot frame) and goal distance from setTranslation.
    private double forwardIps = 0;
    private double leftIps = 0;
    private double goalDistanceIn = Double.NaN;
    /** Lead (deg, CCW+) added to the goal direction in the last update. */
    private double leadDeg = 0;
    /** Search stick locked out: a target has been seen and not lost since. */
    private boolean searchLocked = false;
    /** Time since the target was last visible (s). */
    private double targetNotSeenSec = 0;
    /** How long the manual stick has been pushing the turret against a limit (s). */
    private double manualAtLimitSec = 0;
    // Odometry aim (setFieldAim).
    private boolean fieldAimValid = false;
    private double fieldBearingDeg = Double.NaN;
    private int fieldGoalId = Integer.MIN_VALUE;
    /** Correction (deg) added to the odometry goal direction: Limelight / stick adjustments. */
    private double fieldBiasDeg = 0;

    /** @param startPosition servo position the turret is at when tracking starts */
    public TurretTracker(double startPosition) {
        this(startPosition, Constants.TURRET_HOLD_POSITION);
    }

    /**
     * @param startPosition servo position the turret is at when tracking starts
     * @param homePosition  servo position to return to if the Limelight stops sending data
     *                      (e.g. a launch's TurretDirection)
     */
    public TurretTracker(double startPosition, double homePosition) {
        this.homePosition = homePosition;
        double a = positionToAngle(Constants.TURRET_MIN_POSITION);
        double b = positionToAngle(Constants.TURRET_MAX_POSITION);
        minAngleDeg = Math.min(a, b);
        maxAngleDeg = Math.max(a, b);
        commandedDeg = clamp(positionToAngle(startPosition), minAngleDeg, maxAngleDeg);
        aimDeg = commandedDeg;
    }

    /** Turret angle (deg, CCW+, 0 = forward) for a servo position. */
    public static double positionToAngle(double position) {
        return (position - Constants.TURRET_FORWARD_POSITION)
                * Constants.TURRET_DEG_PER_SERVO_UNIT * Constants.TURRET_DIRECTION_SIGN;
    }

    /** Servo position for a turret angle (deg, CCW+, 0 = forward). */
    public static double angleToPosition(double angleDeg) {
        return Constants.TURRET_FORWARD_POSITION
                + angleDeg / (Constants.TURRET_DEG_PER_SERVO_UNIT * Constants.TURRET_DIRECTION_SIGN);
    }

    /**
     * Servo position for a turret angle, using whichever equivalent angle (+/-360) is within the
     * turret's travel and closest to nearDeg; NaN if the angle is in the unreachable gap.
     */
    public static double reachablePosition(double angleDeg, double nearDeg) {
        if (!Double.isFinite(angleDeg)) return Double.NaN;
        double a = positionToAngle(Constants.TURRET_MIN_POSITION);
        double b = positionToAngle(Constants.TURRET_MAX_POSITION);
        double lo = Math.min(a, b);
        double hi = Math.max(a, b);
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double candidate = angleDeg + 360.0 * k;
            if (candidate >= lo && candidate <= hi && (Double.isNaN(best)
                    || Math.abs(candidate - nearDeg) < Math.abs(best - nearDeg))) {
                best = candidate;
            }
        }
        return Double.isNaN(best) ? Double.NaN : angleToPosition(best);
    }

    /**
     * Call after the Pinpoint heading is reset (or jumps for any other reason) so the jump is
     * not treated as the robot turning.
     */
    public void resetHeadingReference() {
        lastHeadingDeg = Double.NaN;
    }

    /**
     * Launch on the move: robot velocity and goal distance for the next {@link #update} (see
     * {@link LaunchOnTheMove}). Not calling it (or a NaN distance) leaves the turret as before.
     *
     * @param forwardIps robot velocity along its front (in/s)
     * @param leftIps    robot velocity toward its left side (in/s)
     * @param distanceIn distance to the goal (in), NaN if unknown
     */
    public void setTranslation(double forwardIps, double leftIps, double distanceIn) {
        this.forwardIps = Double.isFinite(forwardIps) ? forwardIps : 0;
        this.leftIps = Double.isFinite(leftIps) ? leftIps : 0;
        this.goalDistanceIn = distanceIn;
    }

    /**
     * Odometry aim for the next {@link #update} (see the class comment). Call every loop;
     * valid = false (pose unknown) goes back to Limelight-only tracking from where it is.
     *
     * @param valid      the bearing is known this loop
     * @param bearingDeg goal direction from the field position (deg, robot frame, CCW+)
     * @param goalId     which goal (FieldAim.getGoalId()); a change resets the correction
     */
    public void setFieldAim(boolean valid, double bearingDeg, int goalId) {
        fieldAimValid = valid && Double.isFinite(bearingDeg);
        fieldBearingDeg = bearingDeg;
        if (fieldAimValid && goalId != fieldGoalId) {
            fieldGoalId = goalId;
            fieldBiasDeg = 0; // the correction was for the other goal
        }
    }

    /**
     * Call instead of {@link #update} while the Limelight is not sending data. Forgets the
     * target and returns the servo position for the home position (TURRET_HOLD_POSITION, the
     * INIT position, unless another was given; kept within the limits). When data returns,
     * tracking starts again from there.
     */
    public double limelightLost() {
        commandedDeg = clamp(positionToAngle(homePosition), minAngleDeg, maxAngleDeg);
        aimDeg = commandedDeg;
        hasAim = false;
        visionHoldoffSec = 0;
        lastFrameStampNanos = Long.MIN_VALUE;
        swinging = false;
        lastHeadingDeg = Double.NaN;
        searchLocked = false;
        targetNotSeenSec = 0;
        state = State.LIMELIGHT_LOST;
        return angleToPosition(commandedDeg);
    }

    /**
     * True if the Limelight is sending data: there is a result and it is no older than
     * LIMELIGHT_LOST_TIMEOUT_MS. (A fresh result with no target still counts as connected.)
     */
    public static boolean isLimelightReceiving(
            com.qualcomm.hardware.limelightvision.LLResult result) {
        return result != null && result.getStaleness() <= Constants.LIMELIGHT_LOST_TIMEOUT_MS;
    }

    /**
     * Runs one control step.
     *
     * @param headingRad    Pinpoint heading (radians, CCW+); NaN/infinite disables the assist
     * @param targetVisible true only for a valid, fresh result from the selected pipeline
     * @param txDeg         Limelight tx (deg); ignored unless targetVisible
     * @param frameStampNanos LLResult.getControlHubTimeStampNanos() of the result (changes with
     *                      every new frame); used so each frame's tx is applied only once
     * @param manualInput   -1..1, positive turns the turret counter-clockwise (left)
     * @param dtSec         seconds since the previous call
     * @return servo position to command
     */
    public double update(double headingRad, boolean targetVisible, double txDeg,
                         long frameStampNanos, double manualInput, double dtSec) {
        return update(headingRad, targetVisible, txDeg, frameStampNanos, manualInput, 0, dtSec);
    }

    /**
     * {@link #update(double, boolean, double, long, double, double)} plus a search stick.
     *
     * @param searchInput -1..1, positive turns the turret counter-clockwise (left); used only
     *                    while no target has been seen (see {@link #isSearchLocked()}) and the
     *                    manual input is in its deadband
     */
    public double update(double headingRad, boolean targetVisible, double txDeg,
                         long frameStampNanos, double manualInput, double searchInput,
                         double dtSec) {
        dtSec = Math.max(0, Math.min(dtSec, 0.1));

        // Search lockout: seeing the target locks the search stick out; losing it for
        // TURRET_TARGET_LOST_TIMEOUT_SEC hands it back. Checked before the stick is read, so the
        // loop that first sees the target is already a vision loop.
        if (targetVisible) {
            searchLocked = true;
            targetNotSeenSec = 0;
        } else {
            targetNotSeenSec += dtSec;
            if (targetNotSeenSec >= Constants.TURRET_TARGET_LOST_TIMEOUT_SEC) searchLocked = false;
        }
        if (Math.abs(manualInput) <= Constants.TURRET_MANUAL_DEADBAND && !searchLocked) {
            manualInput = searchInput;
        }

        // Robot rotation since the last loop (deg, CCW+), from the Pinpoint.
        double rotationDeg = 0;
        double headingDeg = Math.toDegrees(headingRad);
        if (Double.isFinite(headingDeg)) {
            if (!Double.isNaN(lastHeadingDeg)) rotationDeg = wrap180(headingDeg - lastHeadingDeg);
            lastHeadingDeg = headingDeg;
        } else {
            lastHeadingDeg = Double.NaN;
        }

        // Where the turret is now relative to the field direction it pointed last loop.
        double turretNowDeg = commandedDeg - rotationDeg;
        if (hasAim) aimDeg -= rotationDeg;
        // Odometry aim: the goal direction comes from the field position (it already includes
        // this loop's turn and motion), plus the correction learned from the Limelight.
        boolean fieldAim = fieldAimValid;
        if (fieldAim) {
            aimDeg = fieldBearingDeg + fieldBiasDeg;
            hasAim = true;
        }

        // Launch on the move: the goal direction also changes as the robot moves sideways to it.
        // For a goal at bearing b and distance d (robot frame, x forward, y left), moving at
        // (vf, vl) turns the bearing at (sin(b) * vf - cos(b) * vl) / d rad/s. (Not needed with
        // odometry aim: the bearing is worked out from the position every loop.)
        boolean motionKnown = LaunchTuning.LOTM_ENABLED && Double.isFinite(goalDistanceIn)
                && goalDistanceIn >= Constants.LOTM_MIN_DISTANCE_IN;
        if (hasAim && motionKnown && !fieldAim) {
            double b = Math.toRadians(aimDeg);
            double rateRad = (Math.sin(b) * forwardIps - Math.cos(b) * leftIps) / goalDistanceIn;
            aimDeg += Math.toDegrees(rateRad) * dtSec;
        }

        // Use each Limelight frame at most once, and only after the turret has settled from the
        // previous correction. Frames that arrive while waiting are skipped (but remembered), so
        // the next correction uses a frame taken after the turret stopped moving.
        visionHoldoffSec = Math.max(0, visionHoldoffSec - dtSec);
        if (visionHoldoffSec == 0) swinging = false;
        boolean newFrame = frameStampNanos != lastFrameStampNanos;
        lastFrameStampNanos = frameStampNanos;
        boolean visionUsable = targetVisible && Double.isFinite(txDeg) && newFrame
                && visionHoldoffSec == 0;
        boolean correcting = false;

        boolean manual = Math.abs(manualInput) > Constants.TURRET_MANUAL_DEADBAND;
        if (!manual) manualAtLimitSec = 0;
        if (manual) {
            // The stick moves the turret; the goal direction is what it points at minus the lead.
            // Past a limit, the turret stops there; held past it for TURRET_MANUAL_WRAP_DWELL_SEC,
            // it swings around to the other end (the same direction, just past the gap).
            double wantedDeg = commandedDeg
                    + manualInput * Constants.TURRET_MANUAL_RATE_DEG_PER_SEC * dtSec;
            boolean pastMax = wantedDeg > maxAngleDeg;
            boolean pastMin = wantedDeg < minAngleDeg;
            if (pastMax || pastMin) {
                manualAtLimitSec += dtSec;
                if (manualAtLimitSec >= Constants.TURRET_MANUAL_WRAP_DWELL_SEC) {
                    wantedDeg = pastMax ? minAngleDeg : maxAngleDeg;
                    manualAtLimitSec = 0;
                } else {
                    wantedDeg = pastMax ? maxAngleDeg : minAngleDeg;
                }
            } else {
                manualAtLimitSec = 0;
            }
            aimDeg = wantedDeg - leadDeg;
            hasAim = true;
            if (fieldAim) fieldBiasDeg = wrap180(aimDeg - fieldBearingDeg); // stick trims it
            visionHoldoffSec = Constants.TURRET_VISION_SETTLE_SEC;
            state = State.MANUAL;
        } else if (visionUsable) {
            // Camera turns with the turret: target to the right (tx > 0) = turret too far left,
            // so turn clockwise (negative angle). The goal is at turretNowDeg + errorDeg; move
            // the goal-direction estimate part of the way there. (With no lead, the estimate is
            // where the turret points, so this is the same as correcting the turret by tx.)
            double errorDeg = -Constants.TURRET_TX_SIGN * txDeg;
            double baseDeg = hasAim ? aimDeg : turretNowDeg;
            double residualDeg = wrap180(turretNowDeg + errorDeg - baseDeg);
            if (Math.abs(residualDeg) < Constants.TURRET_TX_DEADBAND_DEG) residualDeg = 0;
            aimDeg = baseDeg + Constants.TURRET_VISION_GAIN * residualDeg;
            hasAim = true;
            // Odometry aim: keep the Limelight's correction as the field bias.
            if (fieldAim) fieldBiasDeg = wrap180(aimDeg - fieldBearingDeg);
            correcting = true;
            state = State.TRACKING;
        } else if (hasAim && targetVisible) {
            state = State.TRACKING; // waiting for the turret to settle / a new frame
        } else if (!hasAim) {
            state = State.WAITING_FOR_TARGET;
            return angleToPosition(commandedDeg);
        } else {
            state = fieldAim ? State.ODOMETRY : State.HOLDING;
        }

        // Lead: the ball keeps the robot's sideways velocity v_perp (CCW+ across the line to the
        // goal), so aim asin(v_perp / ball speed) the other way to cancel it.
        double lead = 0;
        if (motionKnown && LaunchTuning.LOTM_BALL_SPEED_IPS > 0) {
            double b = Math.toRadians(aimDeg);
            double vPerp = -Math.sin(b) * forwardIps + Math.cos(b) * leftIps;
            double ratio = clamp(LaunchTuning.LOTM_LEAD_GAIN * vPerp
                    / LaunchTuning.LOTM_BALL_SPEED_IPS, -0.9, 0.9);
            lead = clamp(-Math.toDegrees(Math.asin(ratio)),
                    -LaunchTuning.LOTM_MAX_LEAD_DEG, LaunchTuning.LOTM_MAX_LEAD_DEG);
        }
        leadDeg = lead;

        double targetDeg = reachableAngle(aimDeg + lead, rotationDeg, dtSec);
        double moveDeg = Math.abs(targetDeg - commandedDeg);
        double travelSec = moveDeg / Constants.TURRET_SWING_SPEED_DEG_PER_SEC;
        if (correcting) {
            // Don't trust the Limelight again until this correction should be finished.
            visionHoldoffSec = travelSec + Constants.TURRET_VISION_SETTLE_SEC;
        }
        if (moveDeg > 90) {
            // Big swing (wrap to the other end): ignore the Limelight until it should be done.
            visionHoldoffSec = Math.max(visionHoldoffSec,
                    travelSec + Constants.TURRET_VISION_SETTLE_SEC);
            swinging = true;
        }
        if (swinging && state != State.MANUAL) state = State.SWINGING;
        commandedDeg = targetDeg;
        // Keep the aim close to the commanded angle so it doesn't wind up past +/-360.
        aimDeg = commandedDeg + wrap180(aimDeg - commandedDeg);
        return angleToPosition(commandedDeg);
    }

    /**
     * The turret angle to command for an aim: the equivalent (+/-360) reachable angle closest to
     * the current one, or, if none is reachable, the end the target will come around to.
     */
    private double reachableAngle(double aim, double rotationDeg, double dtSec) {
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double candidate = aim + 360.0 * k;
            if (candidate >= minAngleDeg && candidate <= maxAngleDeg
                    && (Double.isNaN(best)
                    || Math.abs(candidate - commandedDeg) < Math.abs(best - commandedDeg))) {
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) return best;

        // Unreachable gap. The aim moves opposite to the robot's rotation.
        double turnRate = dtSec > 0 ? rotationDeg / dtSec : 0;
        if (state != State.MANUAL) state = State.WAITING_AT_LIMIT;
        if (turnRate < -Constants.TURRET_WRAP_MIN_TURN_RATE_DEG_PER_SEC) {
            // Robot turning clockwise: the aim passes the max end and reappears at the min end.
            return minAngleDeg;
        }
        if (turnRate > Constants.TURRET_WRAP_MIN_TURN_RATE_DEG_PER_SEC) {
            return maxAngleDeg;
        }
        // Not turning: wait at whichever end is closer to the target.
        double pastMax = wrap360(aim - maxAngleDeg);
        double beforeMin = wrap360(minAngleDeg - aim);
        return pastMax <= beforeMin ? maxAngleDeg : minAngleDeg;
    }

    public State getState() {
        return state;
    }

    /** Last commanded turret angle (deg, CCW+, 0 = forward). */
    public double getCommandedAngleDeg() {
        return commandedDeg;
    }

    /** Estimated goal direction (deg, CCW+, robot frame), before lead and limits. */
    public double getAimAngleDeg() {
        return aimDeg;
    }

    /** Launch-on-the-move lead (deg, CCW+) added to the goal direction in the last update. */
    public double getLeadDeg() {
        return leadDeg;
    }

    /** Odometry aim was used in the last update. */
    public boolean isFieldAimActive() {
        return fieldAimValid;
    }

    /** Odometry aim: goal direction from the field position (deg, robot frame), NaN if none. */
    public double getFieldBearingDeg() {
        return fieldAimValid ? fieldBearingDeg : Double.NaN;
    }

    /** Odometry aim: correction (deg) the Limelight / sticks added to the odometry direction. */
    public double getFieldBiasDeg() {
        return fieldBiasDeg;
    }

    /** True while the search stick is locked out (a target was seen and not lost since). */
    public boolean isSearchLocked() {
        return searchLocked;
    }

    public double getMinAngleDeg() {
        return minAngleDeg;
    }

    public double getMaxAngleDeg() {
        return maxAngleDeg;
    }

    private static double wrap180(double deg) {
        double w = wrap360(deg);
        return w >= 180 ? w - 360 : w;
    }

    private static double wrap360(double deg) {
        double w = deg % 360.0;
        return w < 0 ? w + 360 : w;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
