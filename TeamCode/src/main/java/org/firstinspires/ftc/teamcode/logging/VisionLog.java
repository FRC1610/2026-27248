package org.firstinspires.ftc.teamcode.logging;

import com.qualcomm.hardware.limelightvision.LLResult;

import java.util.List;
import java.util.Locale;

/**
 * Auto logging of what the Limelight returned and where the turret was commanded, as LaunchLog
 * note rows, so a turret that didn't aim can be traced afterwards (2026-12-05: in auto the
 * turret sat in WAITING_FOR_TARGET for two launches and the log couldn't say why).
 *
 * <ul>
 *   <li>VISION: receiving, valid, the result's pipeline vs the selected one, tag count, tx, age,
 *       whether it counted as a target, and the turret command/state. Written at most every
 *       intervalSec, and at once whenever receiving / valid / pipeline / target-visible changes.
 *   <li>TURRET_CMD: the turret command moved (from -&gt; to), with why. The servo has no
 *       position feedback, so this is the command, not where the turret physically is.
 * </ul>
 */
public class VisionLog {
    /** Smallest command change (servo position) written as TURRET_CMD. */
    private static final double TURRET_CMD_MIN_CHANGE = 0.005;

    private final double intervalSec;
    private double lastLogSec = Double.NEGATIVE_INFINITY;
    private int lastKey = Integer.MIN_VALUE;

    /** @param intervalSec longest gap (s) between VISION rows while nothing changes */
    public VisionLog(double intervalSec) {
        this.intervalSec = intervalSec;
    }

    /**
     * One VISION row if due (see the class comment). result may be null (no result yet).
     *
     * @param receiving     the Limelight is sending data (TurretTracker.isLimelightReceiving)
     * @param targetVisible the result counted as a target for aiming
     */
    public void vision(LaunchLog log, double nowSec, LLResult result, int selectedPipeline,
                       boolean receiving, boolean targetVisible, double turretCmd,
                       String turretState, double setpointRpm, double actualRpm) {
        if (log == null) return;
        boolean valid = result != null && result.isValid();
        int llPipeline = result == null ? -1 : result.getPipelineIndex();
        int key = (receiving ? 1 : 0) | (valid ? 2 : 0) | (targetVisible ? 4 : 0)
                | ((llPipeline + 1) << 3);
        if (key == lastKey && nowSec - lastLogSec < intervalSec) return;
        lastKey = key;
        lastLogSec = nowSec;

        int tags = 0;
        double tx = Double.NaN;
        long ageMs = -1;
        if (result != null) {
            List<?> fiducials = result.getFiducialResults();
            tags = fiducials == null ? 0 : fiducials.size();
            if (valid) tx = result.getTx();
            ageMs = result.getStaleness();
        }
        log.note(nowSec, "VISION", String.format(Locale.US,
                        "receiving=%b;valid=%b;ll_pipeline=%d;selected=%d;tags=%d;tx=%.2f;"
                                + "age_ms=%d;target_visible=%b;turret_cmd=%.3f;turret_state=%s",
                        receiving, valid, llPipeline, selectedPipeline, tags, tx, ageMs,
                        targetVisible, turretCmd, turretState),
                setpointRpm, actualRpm);
    }

    /** A TURRET_CMD row if the command moves by more than TURRET_CMD_MIN_CHANGE. */
    public void turretCommand(LaunchLog log, double nowSec, double from, double to, String why,
                              double setpointRpm, double actualRpm) {
        if (log == null) return;
        if (!Double.isNaN(from) && Math.abs(to - from) <= TURRET_CMD_MIN_CHANGE) return;
        log.note(nowSec, "TURRET_CMD", String.format(Locale.US, "from=%.3f;to=%.3f;why=%s",
                from, to, why), setpointRpm, actualRpm);
    }
}
