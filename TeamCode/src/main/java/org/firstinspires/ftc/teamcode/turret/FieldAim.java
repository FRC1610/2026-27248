package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Which goal to aim at, and where it is from the robot, from the robot's field position
 * (Pedro field coordinates, inches). Pure logic, no hardware.
 *
 * <p>The robot aims at its alliance's goal on the half of the field it is in: above the
 * midline (FIELD_MIDLINE_Y_IN) the upper-half goal, below it the lower-half goal. It switches
 * only once the robot is FIELD_MIDLINE_HYSTERESIS_IN past the line, so it can't flip back and
 * forth while driving along it. Crossing the line swings the turret to the other goal, roughly
 * 180 degrees around.
 *
 * <p>Goal points are the blue hive's ends (BLUE_GOAL_UPPER/LOWER), mirrored for red. The
 * Limelight pipeline isn't changed: TeleOp keeps the all-tags alliance pipeline (only one goal's
 * tags are in view from a shooting position), and auto picks its own per launch.
 */
public class FieldAim {
    private final boolean red;
    /** The half the robot is in (goal chosen); null until the first valid update. */
    private Boolean upperHalf = null;
    private boolean valid = false;
    private double bearingDeg = Double.NaN;
    private double distanceIn = Double.NaN;
    private boolean switchedThisLoop = false;

    public FieldAim(boolean redAlliance) {
        this.red = redAlliance;
    }

    /**
     * Goal aim point (field x, y in inches) for an alliance and half: the blue point, or its
     * mirror for red.
     */
    public static double[] goalPoint(boolean red, boolean upperHalf) {
        // Red's upper-half goal is the mirror of blue's lower-half goal, and vice versa.
        boolean blueUpper = red != upperHalf;
        double x = blueUpper ? Constants.BLUE_GOAL_UPPER_X : Constants.BLUE_GOAL_LOWER_X;
        double y = blueUpper ? Constants.BLUE_GOAL_UPPER_Y : Constants.BLUE_GOAL_LOWER_Y;
        return red ? new double[]{144.0 - x, 144.0 - y} : new double[]{x, y};
    }

    /**
     * Start pose (field x, y in inches, heading in rad) for an alliance and start routine,
     * mirrored for red the same way as the auto poses.
     */
    public static double[] startPose(boolean red, boolean secondary) {
        double x = secondary ? Constants.SECONDARY_START_X : Constants.PRIMARY_START_X;
        double y = secondary ? Constants.SECONDARY_START_Y : Constants.PRIMARY_START_Y;
        double h = secondary ? Constants.SECONDARY_START_HEADING_DEG
                : Constants.PRIMARY_START_HEADING_DEG;
        return red ? new double[]{144.0 - x, 144.0 - y, Math.toRadians(h + 180.0)}
                : new double[]{x, y, Math.toRadians(h)};
    }

    /**
     * One loop: picks the goal for the robot's half and works out its direction and distance.
     * Invalid (and the goal choice kept) if the pose isn't known.
     *
     * @param xIn        robot field X (in)
     * @param yIn        robot field Y (in)
     * @param headingRad robot field heading (rad, CCW+)
     */
    public void update(double xIn, double yIn, double headingRad) {
        switchedThisLoop = false;
        valid = Double.isFinite(xIn) && Double.isFinite(yIn) && Double.isFinite(headingRad);
        if (!valid) {
            bearingDeg = Double.NaN;
            distanceIn = Double.NaN;
            return;
        }
        double mid = Constants.FIELD_MIDLINE_Y_IN;
        double band = Constants.FIELD_MIDLINE_HYSTERESIS_IN;
        if (upperHalf == null) {
            upperHalf = yIn >= mid;
        } else if (upperHalf && yIn < mid - band) {
            upperHalf = false;
            switchedThisLoop = true;
        } else if (!upperHalf && yIn > mid + band) {
            upperHalf = true;
            switchedThisLoop = true;
        }

        // Turret center on the field.
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double tx = xIn + c * Constants.TURRET_CENTER_FORWARD_IN
                - s * Constants.TURRET_CENTER_LEFT_IN;
        double ty = yIn + s * Constants.TURRET_CENTER_FORWARD_IN
                + c * Constants.TURRET_CENTER_LEFT_IN;
        double[] goal = goalPoint(red, upperHalf);
        double dx = goal[0] - tx;
        double dy = goal[1] - ty;
        distanceIn = Math.hypot(dx, dy);
        bearingDeg = wrap180(Math.toDegrees(Math.atan2(dy, dx) - headingRad));
    }

    /** The last update had a pose: bearing and distance are set. */
    public boolean isValid() {
        return valid;
    }

    /** Goal direction (deg, robot frame, CCW+, 0 = straight forward), NaN if not valid. */
    public double getBearingDeg() {
        return bearingDeg;
    }

    /** Distance from the turret center to the goal point (in), NaN if not valid. */
    public double getDistanceIn() {
        return distanceIn;
    }

    /** Aiming at the upper-half goal (false = lower); null before the first valid update. */
    public Boolean isUpperHalf() {
        return upperHalf;
    }

    /** Goal id for TurretTracker.setFieldAim: 1 = upper-half goal, 0 = lower, -1 = none yet. */
    public int getGoalId() {
        return upperHalf == null ? -1 : (upperHalf ? 1 : 0);
    }

    /** The goal changed this loop (the robot crossed the midline). */
    public boolean isSwitchedThisLoop() {
        return switchedThisLoop;
    }

    /** "UPPER", "LOWER" or "NONE", for logs and telemetry. */
    public String getGoalName() {
        return upperHalf == null ? "NONE" : (upperHalf ? "UPPER" : "LOWER");
    }

    private static double wrap180(double deg) {
        double w = deg % 360.0;
        if (w < 0) w += 360.0;
        return w >= 180.0 ? w - 360.0 : w;
    }
}
