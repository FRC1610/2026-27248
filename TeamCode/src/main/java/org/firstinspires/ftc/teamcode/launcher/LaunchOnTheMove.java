package org.firstinspires.ftc.teamcode.launcher;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.turret.TurretTracker;

/**
 * Launch on the move (turret only): robot velocity and goal distance for {@link TurretTracker}.
 * Pure logic, no hardware: call {@link #update} once per loop with the Pinpoint pose and the
 * Limelight distance, then pass {@link #getForwardIps()}, {@link #getLeftIps()} and
 * {@link #getDistanceIn()} to {@link TurretTracker#setTranslation}.
 *
 * <p>Velocity is the change in Pinpoint X/Y, turned into the robot frame (forward, left) with the
 * Pinpoint heading and smoothed (LOTM_VELOCITY_FILTER_SEC). Differentiating the pose avoids any
 * question of which frame the Pinpoint's own velocity outputs use. A pose jump faster than
 * LOTM_MAX_VALID_SPEED_IPS (Pinpoint glitch) resets the estimate to zero.
 *
 * <p>Distance is the Limelight's distance to the goal tag, held for LOTM_DISTANCE_HOLD_SEC after
 * the tag is lost so the turret keeps compensating while it briefly can't see the goal.
 *
 * <p>Corrects only for sideways motion (turret lead), not for range change toward/away from the
 * goal: the flywheel speed is not changed.
 */
public class LaunchOnTheMove {
    private double lastX = Double.NaN;
    private double lastY = Double.NaN;
    private double forwardIps = 0;
    private double leftIps = 0;
    private double distanceIn = Double.NaN;
    private double sinceDistanceSec = Double.POSITIVE_INFINITY;

    /**
     * @param poseValid   the Pinpoint pose is current and trusted this loop
     * @param xIn         Pinpoint X (in)
     * @param yIn         Pinpoint Y (in)
     * @param headingRad  Pinpoint heading (rad, CCW+), the frame X/Y are integrated in
     * @param distanceIn  Limelight distance to the goal tag (in), NaN if not seen this loop
     * @param dtSec       seconds since the previous call
     */
    public void update(boolean poseValid, double xIn, double yIn, double headingRad,
                       double distanceIn, double dtSec) {
        // Goal distance, held briefly after the tag is lost.
        if (Double.isFinite(distanceIn) && distanceIn > 0) {
            this.distanceIn = distanceIn;
            sinceDistanceSec = 0;
        } else {
            sinceDistanceSec += Math.max(0, dtSec);
            if (sinceDistanceSec > Constants.LOTM_DISTANCE_HOLD_SEC) this.distanceIn = Double.NaN;
        }

        // Robot velocity from the pose change.
        if (!poseValid || !Double.isFinite(xIn) || !Double.isFinite(yIn)
                || !Double.isFinite(headingRad) || dtSec <= 1e-4) {
            reset();
            return;
        }
        if (Double.isNaN(lastX)) {
            lastX = xIn;
            lastY = yIn;
            return;
        }
        double vx = (xIn - lastX) / dtSec;
        double vy = (yIn - lastY) / dtSec;
        lastX = xIn;
        lastY = yIn;
        if (Math.hypot(vx, vy) > Constants.LOTM_MAX_VALID_SPEED_IPS) {
            reset(); // glitch or pose reset, not real motion
            lastX = xIn;
            lastY = yIn;
            return;
        }
        // Field (Pinpoint) frame -> robot frame.
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double fwd = c * vx + s * vy;
        double left = -s * vx + c * vy;
        double alpha = Constants.LOTM_VELOCITY_FILTER_SEC <= 0 ? 1
                : Math.min(1, dtSec / Constants.LOTM_VELOCITY_FILTER_SEC);
        forwardIps += alpha * (fwd - forwardIps);
        leftIps += alpha * (left - leftIps);
    }

    /** Forget the velocity (e.g. Pinpoint lost); the distance is kept. */
    public void reset() {
        lastX = Double.NaN;
        lastY = Double.NaN;
        forwardIps = 0;
        leftIps = 0;
    }

    /** Smoothed robot velocity along its front (in/s). */
    public double getForwardIps() {
        return forwardIps;
    }

    /** Smoothed robot velocity toward its left side (in/s). */
    public double getLeftIps() {
        return leftIps;
    }

    /** Goal distance (in), or NaN if not known recently. */
    public double getDistanceIn() {
        return distanceIn;
    }
}
