package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.teamcode.HeadingFusion;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.Supplier;

/**
 * Watches the heading every loop and writes the changes worth knowing to {@link HeadingLog}:
 * SOURCE_CHANGE (Pinpoint &lt;-&gt; IMU fallback &lt;-&gt; none) and PINPOINT_LOST / PINPOINT_RECOVERED
 * (reads failing or status not READY). Also a shortcut for one-off events with the latest
 * readings filled in.
 *
 * <p>Pinpoint diagnostics: each PINPOINT_LOST records the Pinpoint's exact status (e.g.
 * FAULT_BAD_READ, NOT_READY, FAULT_X_POD_NOT_DETECTED), the read error if the I2C read threw,
 * the Pinpoint's own loop time / frequency, and the time since it last recovered; each
 * PINPOINT_RECOVERED records how long it was lost. {@link #getLossSummary()} counts losses by
 * status for the end-of-OpMode line.
 */
public class HeadingMonitor {
    private final String opMode;
    private HeadingFusion.Source lastSource = null;
    private boolean lastPinpointOk = true;
    private int pinpointLosses = 0;
    private double lostSinceSec = Double.NaN;
    private double recoveredAtSec = Double.NaN;
    private double totalLostSec = 0;
    private double longestLostSec = 0;
    private final Map<String, Integer> lossesByStatus = new TreeMap<>();
    private double lastPinpointRad = Double.NaN;
    private double lastImuRad = Double.NaN;
    private double lastHeadingRad = Double.NaN;

    public HeadingMonitor(String opMode) {
        this.opMode = opMode;
    }

    /** Call once per loop after HeadingFusion.update() (no Pinpoint diagnostics). */
    public void update(double tSec, boolean pinpointOk, double pinpointRad, double imuRad,
                       double headingRad, HeadingFusion.Source source) {
        update(tSec, pinpointOk, pinpointRad, imuRad, headingRad, source, null, null);
    }

    /**
     * Call once per loop after HeadingFusion.update().
     *
     * @param pinpointStatus supplies the Pinpoint status name (only called on a loss)
     * @param diagnostics    supplies a one-line diagnostics string (only called on a change)
     */
    public void update(double tSec, boolean pinpointOk, double pinpointRad, double imuRad,
                       double headingRad, HeadingFusion.Source source,
                       Supplier<String> pinpointStatus, Supplier<String> diagnostics) {
        lastPinpointRad = pinpointRad;
        lastImuRad = imuRad;
        lastHeadingRad = headingRad;
        if (pinpointOk != lastPinpointOk) {
            String diag = diagnostics == null ? "" : diagnostics.get();
            if (!pinpointOk) {
                pinpointLosses++;
                lostSinceSec = tSec;
                String status = pinpointStatus == null ? "?" : pinpointStatus.get();
                Integer n = lossesByStatus.get(status);
                lossesByStatus.put(status, n == null ? 1 : n + 1);
                log(tSec, "PINPOINT_LOST", String.format(Locale.US,
                        "loss=%d;since_last_recovery_s=%.2f;%s", pinpointLosses,
                        tSec - recoveredAtSec, diag));
            } else {
                double lostSec = Double.isNaN(lostSinceSec) ? Double.NaN : tSec - lostSinceSec;
                if (Double.isFinite(lostSec)) {
                    totalLostSec += lostSec;
                    longestLostSec = Math.max(longestLostSec, lostSec);
                }
                recoveredAtSec = tSec;
                log(tSec, "PINPOINT_RECOVERED", String.format(Locale.US,
                        "loss=%d;lost_ms=%.0f;%s", pinpointLosses, lostSec * 1000.0, diag));
            }
            lastPinpointOk = pinpointOk;
        }
        if (source != lastSource) {
            HeadingFusion.Source previous = lastSource;
            lastSource = source;
            if (previous != null) log(tSec, "SOURCE_CHANGE", previous + "->" + source);
        }
    }

    /** Logs an event with the latest readings from {@link #update}. */
    public void log(double tSec, String event, String detail) {
        HeadingLog.log(opMode, tSec, event, lastPinpointRad, lastImuRad, lastHeadingRad,
                lastSource == null ? null : lastSource.name(), detail);
    }

    /** Logs an event with explicit readings (e.g. before the first update). */
    public void log(double tSec, String event, double pinpointRad, double imuRad,
                    double headingRad, String detail) {
        HeadingLog.log(opMode, tSec, event, pinpointRad, imuRad, headingRad,
                lastSource == null ? null : lastSource.name(), detail);
    }

    /** Times the Pinpoint was lost this OpMode. */
    public int getPinpointLosses() {
        return pinpointLosses;
    }

    /** e.g. "losses=29;lost_total_s=0.9;longest_ms=45;by_status={FAULT_BAD_READ=29}". */
    public String getLossSummary() {
        return String.format(Locale.US, "losses=%d;lost_total_s=%.2f;longest_ms=%.0f;by_status=%s",
                pinpointLosses, totalLostSec, longestLostSec * 1000.0, lossesByStatus);
    }
}
