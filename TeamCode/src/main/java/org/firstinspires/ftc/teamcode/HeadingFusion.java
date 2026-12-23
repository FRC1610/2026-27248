package org.firstinspires.ftc.teamcode;


/**
 * Picks the robot heading for driving from the Pinpoint, with the Control Hub IMU as a backup.
 * Pure logic, no hardware: call {@link #update} once per loop.
 *
 * <p>All headings are radians, counter-clockwise positive, in the Pinpoint's frame (0 = the
 * robot's facing when the Pinpoint was last zeroed). The start offset is added by the caller.
 *
 * <ul>
 *   <li><b>PINPOINT</b> (normal): the Pinpoint heading is used. The difference to the IMU
 *       heading is followed slowly (OFFSET_FOLLOW_RATE per loop), which absorbs slow IMU drift
 *       but still shows a frozen or jumping Pinpoint as a disagreement.
 *   <li><b>IMU</b> (backup): if the Pinpoint is not ready, or its heading jumps more than
 *       HEADING_JUMP_DEG away from the IMU (e.g. it rebooted and reset to 0), the IMU heading
 *       plus the remembered difference is used, so driving continues without a jump. The Pinpoint
 *       is trusted again after agreeing with the IMU for PINPOINT_RETRUST_LOOPS loops in a row;
 *       {@link #takeRealignRequest} asks the caller to write the correct heading back to it.
 *       If HEADING_REALIGN_MAX_WRITES writes don't bring it within HEADING_AGREE_DEG, the
 *       Pinpoint is taken back as it is when within HEADING_JUMP_DEG (the IMU offset is re-based
 *       to it), otherwise the IMU stays in use with no more writes.
 *   <li><b>Slow drift</b>: the follow above would also absorb a Pinpoint whose heading creeps
 *       (2026-12-17: 177 deg in 5 min standing still, the IMU steady). So while the robot isn't
 *       turning (IMU under HEADING_DRIFT_MAX_TURN_DEG_PER_SEC), the change in Pinpoint-minus-IMU
 *       is added up; if over HEADING_DRIFT_WINDOW_SEC it exceeds HEADING_DRIFT_MAX_DEG_PER_SEC,
 *       the Pinpoint is distrusted and realigned to the IMU-based heading, as after a jump.
 *       Turning time is left out so IMU scale error in fast spins doesn't count as drift.
 *       {@link #takeDriftDeg} reports each event once.
 *   <li><b>NONE</b>: neither is usable; the caller should drive robot-centric.
 * </ul>
 */
public class HeadingFusion {
    public enum Source { PINPOINT, IMU, NONE }

    /** Loops to wait between two realign requests (lets the Pinpoint apply the last one). */
    private static final int REALIGN_COOLDOWN_LOOPS = 10;
    /** Fraction of the Pinpoint-IMU disagreement absorbed into the offset each loop. */
    private static final double OFFSET_FOLLOW_RATE = 0.02;
    /** One-loop change in Pinpoint-minus-IMU (deg) above which it's a jump, not drift. */
    private static final double DRIFT_STEP_MAX_DEG = 5.0;
    /** Loop gap (s) above which the drift window restarts. */
    private static final double DRIFT_MAX_GAP_SEC = 0.5;

    /** Pinpoint heading minus IMU heading (rad), learned while the Pinpoint is trusted. */
    private double imuOffset = Double.NaN;
    private boolean pinpointTrusted = true;
    private int agreeLoops = 0;
    private int realignCooldown = 0;
    private double realignHeading = Double.NaN;
    /** Realign writes since the Pinpoint was last distrusted (noteRealignWritten). */
    private int realignWrites = 0;
    private double acceptedOffsetDeg = Double.NaN;
    private Source source = Source.NONE;

    // Slow-drift check (see the class comment).
    private double driftWindowStartSec = Double.NaN;
    private double driftSumRad = 0;
    private double driftLastSec = Double.NaN;
    private double driftLastDiffRad = Double.NaN;
    private double driftLastImuRad = Double.NaN;
    private double driftEventDeg = Double.NaN;

    /**
     * Sets the current heading (e.g. 0 after the Pinpoint is zeroed at START or by the driver).
     * Works even if the Pinpoint is down, as long as the IMU reads.
     */
    public void reset(double headingRad, double imuRad) {
        imuOffset = Double.isFinite(imuRad) ? wrap(headingRad - imuRad) : Double.NaN;
        agreeLoops = 0;
        realignCooldown = 0;
        realignHeading = Double.NaN;
        realignWrites = 0;
        restartDriftWindow();
    }

    /**
     * @param pinpointReady Pinpoint status is READY (and its data was read without an error)
     * @param pinpointRad   Pinpoint heading (rad)
     * @param imuRad        IMU yaw (rad), NaN if it could not be read
     * @param nowSec        loop time (s), for the slow-drift check (NaN turns it off)
     * @return heading to drive with (rad), or NaN if there is none
     */
    public double update(boolean pinpointReady, double pinpointRad, double imuRad,
                         double nowSec) {
        boolean pinpointOk = pinpointReady && Double.isFinite(pinpointRad);
        boolean imuOk = Double.isFinite(imuRad);
        boolean canCompare = imuOk && !Double.isNaN(imuOffset);
        if (realignCooldown > 0) realignCooldown--;

        if (!pinpointOk) {
            // Lost: when it comes back it must agree with the IMU before it is used again.
            pinpointTrusted = false;
            agreeLoops = 0;
            realignWrites = 0;
        } else if (canCompare) {
            double expected = wrap(imuRad + imuOffset);
            double errorDeg = Math.abs(Math.toDegrees(wrap(pinpointRad - expected)));
            if (pinpointTrusted) {
                if (errorDeg > Constants.HEADING_JUMP_DEG) {
                    pinpointTrusted = false;
                    agreeLoops = 0;
                    realignWrites = 0;
                    requestRealign(expected);
                } else {
                    checkDrift(pinpointRad, imuRad, nowSec);
                }
            } else if (errorDeg <= Constants.HEADING_AGREE_DEG) {
                if (++agreeLoops >= Constants.PINPOINT_RETRUST_LOOPS) retrust();
            } else if (realignWrites >= Constants.HEADING_REALIGN_MAX_WRITES) {
                // The writes didn't bring it within HEADING_AGREE_DEG (2026-11-30: each write
                // read back ~3 deg off, ~820 writes in one TeleOp). A small, steady difference is
                // a write inaccuracy, not a reset: take the Pinpoint as it is and follow it from
                // here (re-basing the IMU offset), instead of rewriting it forever. A large one
                // stays on the IMU, with no more writes.
                agreeLoops = 0;
                if (errorDeg < Constants.HEADING_JUMP_DEG) {
                    acceptedOffsetDeg = Math.toDegrees(wrap(pinpointRad - expected));
                    imuOffset = wrap(pinpointRad - imuRad);
                    retrust();
                }
            } else {
                agreeLoops = 0;
                requestRealign(expected);
            }
        } else if (!pinpointTrusted) {
            // No IMU to check against: take the Pinpoint back as it is.
            pinpointTrusted = true;
        }

        if (!pinpointTrusted || !pinpointOk || !canCompare) restartDriftWindow();

        if (pinpointOk && pinpointTrusted) {
            if (canCompare) {
                double error = wrap(pinpointRad - wrap(imuRad + imuOffset));
                imuOffset = wrap(imuOffset + OFFSET_FOLLOW_RATE * error);
            } else if (imuOk) {
                imuOffset = wrap(pinpointRad - imuRad);
            }
            source = Source.PINPOINT;
            return pinpointRad;
        }
        if (canCompare) {
            source = Source.IMU;
            return wrap(imuRad + imuOffset);
        }
        source = Source.NONE;
        return Double.NaN;
    }

    /**
     * Adds this loop's change in Pinpoint-minus-IMU to the drift sum (only while not turning) and,
     * at the end of each window, distrusts and realigns a Pinpoint drifting too fast.
     */
    private void checkDrift(double pinpointRad, double imuRad, double nowSec) {
        if (!Double.isFinite(nowSec)) return;
        double diff = wrap(pinpointRad - imuRad);
        if (Double.isNaN(driftLastSec) || nowSec - driftLastSec > DRIFT_MAX_GAP_SEC
                || nowSec <= driftLastSec) {
            startDriftWindow(nowSec, diff, imuRad);
            return;
        }
        double dt = nowSec - driftLastSec;
        double step = wrap(diff - driftLastDiffRad);
        double turnRateDeg = Math.abs(Math.toDegrees(wrap(imuRad - driftLastImuRad))) / dt;
        driftLastSec = nowSec;
        driftLastDiffRad = diff;
        driftLastImuRad = imuRad;
        if (Math.abs(Math.toDegrees(step)) > DRIFT_STEP_MAX_DEG) {
            startDriftWindow(nowSec, diff, imuRad); // a jump: the jump check's job
            return;
        }
        if (turnRateDeg < Constants.HEADING_DRIFT_MAX_TURN_DEG_PER_SEC) driftSumRad += step;
        double windowSec = nowSec - driftWindowStartSec;
        if (windowSec < Constants.HEADING_DRIFT_WINDOW_SEC) return;
        double rateDeg = Math.toDegrees(driftSumRad) / windowSec;
        if (Math.abs(rateDeg) > Constants.HEADING_DRIFT_MAX_DEG_PER_SEC) {
            // The Pinpoint drifted by driftSumRad against the IMU: take it out of the offset and
            // write the IMU-based heading back to the Pinpoint.
            imuOffset = wrap(imuOffset - driftSumRad);
            driftEventDeg = Math.toDegrees(driftSumRad);
            pinpointTrusted = false;
            agreeLoops = 0;
            realignWrites = 0;
            realignCooldown = 0;
            requestRealign(wrap(imuRad + imuOffset));
        }
        startDriftWindow(nowSec, diff, imuRad);
    }

    private void startDriftWindow(double nowSec, double diffRad, double imuRad) {
        driftWindowStartSec = nowSec;
        driftSumRad = 0;
        driftLastSec = nowSec;
        driftLastDiffRad = diffRad;
        driftLastImuRad = imuRad;
    }

    private void restartDriftWindow() {
        driftLastSec = Double.NaN;
        driftSumRad = 0;
    }

    /**
     * If the Pinpoint was just distrusted for slow drift: how far (deg) it drifted from the IMU in
     * that window, else NaN. Its realign request is in {@link #takeRealignRequest}. Each event
     * is returned once.
     */
    public double takeDriftDeg() {
        double d = driftEventDeg;
        driftEventDeg = Double.NaN;
        return d;
    }

    private void requestRealign(double headingRad) {
        if (realignCooldown > 0) return;
        realignHeading = headingRad;
        realignCooldown = REALIGN_COOLDOWN_LOOPS;
    }

    private void retrust() {
        pinpointTrusted = true;
        agreeLoops = 0;
        realignWrites = 0;
    }

    /**
     * The caller wrote the last realign request to the Pinpoint. After
     * HEADING_REALIGN_MAX_WRITES writes that didn't bring it within HEADING_AGREE_DEG, no more are
     * requested (see {@link #takeAcceptedOffsetDeg()}). Requests the caller chose not to write
     * (e.g. Full Auto below AUTO_HEADING_REALIGN_MIN_DEG) don't count.
     */
    public void noteRealignWritten() {
        realignWrites++;
    }

    /**
     * If the Pinpoint was just taken back as it is after HEADING_REALIGN_MAX_WRITES writes didn't
     * fix it: its difference from the IMU-based heading (deg) at that moment, else NaN. Each
     * event is returned once (for logging).
     */
    public double takeAcceptedOffsetDeg() {
        double d = acceptedOffsetDeg;
        acceptedOffsetDeg = Double.NaN;
        return d;
    }

    /**
     * Heading (rad) the caller should write to the Pinpoint so it matches the IMU again, or NaN
     * if none is needed. Each request is returned once.
     */
    public double takeRealignRequest() {
        double h = realignHeading;
        realignHeading = Double.NaN;
        return h;
    }

    public Source getSource() {
        return source;
    }

    private static double wrap(double rad) {
        double w = rad % (2 * Math.PI);
        if (w >= Math.PI) w -= 2 * Math.PI;
        if (w < -Math.PI) w += 2 * Math.PI;
        return w;
    }
}
