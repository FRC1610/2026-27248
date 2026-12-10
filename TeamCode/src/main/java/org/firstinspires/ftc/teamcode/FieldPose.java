package org.firstinspires.ftc.teamcode;

/**
 * The robot's position on the field (Pedro field coordinates, inches) for the whole match, kept
 * from the Pinpoint's X/Y changes. Pure logic, no hardware.
 *
 * <p>TeleOp's Pinpoint frame is not the field frame: it may have been reset at INIT, and its
 * heading is rewritten (driver heading reset, IMU realign). So instead of using the Pinpoint's
 * X/Y directly, each loop's X/Y change is rotated from the Pinpoint's frame into the field
 * frame (by field heading minus Pinpoint heading) and added to the field position. A heading
 * write then only changes that rotation, not the position.
 *
 * <ul>
 *   <li>Start: {@link #reset} with the auto's final position (AutoHandoff) or the start pose.
 *   <li>A change faster than LOTM_MAX_VALID_SPEED_IPS is a Pinpoint glitch or reset, not motion:
 *       skipped (counted in {@link #getGlitches()}).
 *   <li>While the Pinpoint isn't ready, the position holds (not tracking); it resumes from the
 *       next good reading.
 * </ul>
 */
public class FieldPose {
    private double x = Double.NaN;
    private double y = Double.NaN;
    private double headingRad = Double.NaN;
    private double lastRawX = Double.NaN;
    private double lastRawY = Double.NaN;
    private boolean tracking = false;
    private int glitches = 0;
    private boolean glitchThisLoop = false;

    /** Sets the field position (in); the next Pinpoint reading starts the tracking from it. */
    public void reset(double xIn, double yIn) {
        x = xIn;
        y = yIn;
        lastRawX = Double.NaN;
        lastRawY = Double.NaN;
    }

    /**
     * One loop.
     *
     * @param pinpointOk      the Pinpoint read is current and trusted this loop
     * @param rawX            Pinpoint X (in), in its own frame
     * @param rawY            Pinpoint Y (in), in its own frame
     * @param rawHeadingRad   Pinpoint heading (rad), the frame rawX/rawY are integrated in
     * @param fieldHeadingRad the robot's field heading (rad, CCW+); NaN if unknown
     * @param dtSec           seconds since the previous call
     */
    public void update(boolean pinpointOk, double rawX, double rawY, double rawHeadingRad,
                       double fieldHeadingRad, double dtSec) {
        headingRad = fieldHeadingRad;
        glitchThisLoop = false;
        tracking = false;
        if (!pinpointOk || !Double.isFinite(rawX) || !Double.isFinite(rawY)
                || !Double.isFinite(rawHeadingRad) || !Double.isFinite(fieldHeadingRad)) {
            lastRawX = Double.NaN; // resume from the next good reading
            lastRawY = Double.NaN;
            return;
        }
        if (Double.isNaN(lastRawX)) {
            lastRawX = rawX;
            lastRawY = rawY;
            tracking = Double.isFinite(x) && Double.isFinite(y);
            return;
        }
        double dx = rawX - lastRawX;
        double dy = rawY - lastRawY;
        lastRawX = rawX;
        lastRawY = rawY;
        if (Math.hypot(dx, dy) > Constants.LOTM_MAX_VALID_SPEED_IPS * Math.max(dtSec, 0.02)) {
            glitches++;
            glitchThisLoop = true;
            return;
        }
        if (!Double.isFinite(x) || !Double.isFinite(y)) return;
        double rot = fieldHeadingRad - rawHeadingRad;
        double c = Math.cos(rot);
        double s = Math.sin(rot);
        x += c * dx - s * dy;
        y += s * dx + c * dy;
        tracking = true;
    }

    /** Field X (in), NaN if never set. */
    public double getX() {
        return x;
    }

    /** Field Y (in), NaN if never set. */
    public double getY() {
        return y;
    }

    /** Field heading (rad, CCW+) from the last update, NaN if unknown. */
    public double getHeadingRad() {
        return headingRad;
    }

    /** Position and heading are known (the position may be held: see {@link #isTracking()}). */
    public boolean isValid() {
        return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(headingRad);
    }

    /** The position followed the Pinpoint this loop (false while it holds). */
    public boolean isTracking() {
        return tracking;
    }

    /** Pinpoint jumps skipped so far. */
    public int getGlitches() {
        return glitches;
    }

    /** A Pinpoint jump was skipped this loop. */
    public boolean isGlitchThisLoop() {
        return glitchThisLoop;
    }
}
