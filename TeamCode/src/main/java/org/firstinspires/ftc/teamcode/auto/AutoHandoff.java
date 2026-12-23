package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Carries the robot's state from the end of autonomous into TeleOp. Static fields live as long as
 * the Robot Controller app, so they survive the switch from an autonomous OpMode to Main 2026
 * (but not an app restart or robot power cycle).
 *
 * <p>Autonomous calls {@link #save} when it ends; Main 2026 calls {@link #take} once at INIT.
 * A handoff is used only once and only if it is at most AUTO_HANDOFF_MAX_AGE_SEC old, so a later
 * TeleOp run (e.g. practice after moving the robot) starts fresh.
 */
public final class AutoHandoff {
    private AutoHandoff() {
    }

    /** What autonomous left behind. */
    public static final class State {
        /** Pinpoint heading (rad) at the end of autonomous; NaN if it was not available. */
        public final double pinpointHeadingRad;
        /** Last commanded turret servo position. */
        public final double turretPosition;
        /** Flower wedge preset at the end of autonomous: true = UP, false = DOWN. */
        public final boolean flowerWedgeUp;
        /** Seconds since autonomous ended. */
        public final double ageSec;
        /**
         * Field pose (Pedro field coordinates: in, in, rad) at the end of autonomous; NaN if the
         * auto didn't track it (then TeleOp assumes the start pose).
         */
        public final double fieldX;
        public final double fieldY;
        public final double fieldHeadingRad;

        State(double pinpointHeadingRad, double turretPosition, boolean flowerWedgeUp,
              double ageSec, double fieldX, double fieldY, double fieldHeadingRad) {
            this.pinpointHeadingRad = pinpointHeadingRad;
            this.turretPosition = turretPosition;
            this.flowerWedgeUp = flowerWedgeUp;
            this.ageSec = ageSec;
            this.fieldX = fieldX;
            this.fieldY = fieldY;
            this.fieldHeadingRad = fieldHeadingRad;
        }

        /** The field position was handed over (and isn't the bogus (0, 0) corner). */
        public boolean hasFieldPose() {
            return isValidFieldPosition(fieldX, fieldY) && Double.isFinite(fieldHeadingRad);
        }
    }

    /**
     * A usable field position: finite and not exactly (0, 0). The robot's center can't be in the
     * field corner, and a stopped or unread Pinpoint reports (0, 0).
     */
    public static boolean isValidFieldPosition(double x, double y) {
        return Double.isFinite(x) && Double.isFinite(y) && !(x == 0 && y == 0);
    }

    private static boolean saved = false;
    private static double pinpointHeadingRad = Double.NaN;
    private static double turretPosition = Double.NaN;
    private static boolean flowerWedgeUp = true;
    private static double fieldX = Double.NaN;
    private static double fieldY = Double.NaN;
    private static double fieldHeadingRad = Double.NaN;
    private static long savedNanos = 0;
    private static String lastTakeStatus = "NOT_TAKEN";

    /** Call when autonomous ends (also when stopped early), without a field pose. */
    public static synchronized void save(double headingRad, double turret, boolean wedgeUp) {
        save(headingRad, turret, wedgeUp, Double.NaN, Double.NaN, Double.NaN);
    }

    /**
     * Call when autonomous ends (also when stopped early).
     *
     * @param x             field X (in, Pedro coordinates), NaN if unknown
     * @param y             field Y (in)
     * @param fieldHeading  field heading (rad)
     */
    public static synchronized void save(double headingRad, double turret, boolean wedgeUp,
                                         double x, double y, double fieldHeading) {
        fieldX = x;
        fieldY = y;
        fieldHeadingRad = fieldHeading;
        pinpointHeadingRad = headingRad;
        turretPosition = turret;
        flowerWedgeUp = wedgeUp;
        savedNanos = System.nanoTime();
        saved = true;
    }

    /**
     * Returns the handoff and clears it, or null if there is none or it is older than
     * Constants.AUTO_HANDOFF_MAX_AGE_SEC.
     */
    public static synchronized State take() {
        if (!saved) {
            lastTakeStatus = "NO_HANDOFF";
            return null;
        }
        saved = false;
        double ageSec = (System.nanoTime() - savedNanos) / 1e9;
        if (ageSec > Constants.AUTO_HANDOFF_MAX_AGE_SEC) {
            lastTakeStatus = String.format(java.util.Locale.US, "HANDOFF_EXPIRED age_s=%.0f",
                    ageSec);
            return null;
        }
        lastTakeStatus = "HANDOFF_TAKEN";
        return new State(pinpointHeadingRad, turretPosition, flowerWedgeUp, ageSec, fieldX,
                fieldY, fieldHeadingRad);
    }

    /**
     * Result of the last {@link #take}: HANDOFF_TAKEN, NO_HANDOFF (none saved, or already used
     * by an earlier INIT) or "HANDOFF_EXPIRED age_s=...".
     */
    public static synchronized String getLastTakeStatus() {
        return lastTakeStatus;
    }
}
