package org.firstinspires.ftc.teamcode;

/**
 * Watches the heading every loop and writes the changes worth knowing to {@link HeadingLog}:
 * SOURCE_CHANGE (Pinpoint &lt;-&gt; IMU fallback &lt;-&gt; none) and PINPOINT_LOST / PINPOINT_RECOVERED
 * (reads failing or status not READY). Also a shortcut for one-off events with the latest
 * readings filled in.
 */
public class HeadingMonitor {
    private final String opMode;
    private HeadingFusion.Source lastSource = null;
    private boolean lastPinpointOk = true;
    private int pinpointLosses = 0;
    private double lastPinpointRad = Double.NaN;
    private double lastImuRad = Double.NaN;
    private double lastHeadingRad = Double.NaN;

    public HeadingMonitor(String opMode) {
        this.opMode = opMode;
    }

    /** Call once per loop after HeadingFusion.update(). */
    public void update(double tSec, boolean pinpointOk, double pinpointRad, double imuRad,
                       double headingRad, HeadingFusion.Source source) {
        lastPinpointRad = pinpointRad;
        lastImuRad = imuRad;
        lastHeadingRad = headingRad;
        if (pinpointOk != lastPinpointOk) {
            if (!pinpointOk) pinpointLosses++;
            log(tSec, pinpointOk ? "PINPOINT_RECOVERED" : "PINPOINT_LOST",
                    "losses_so_far=" + pinpointLosses);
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
}
