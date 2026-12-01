package org.firstinspires.ftc.teamcode.logging;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Heading events from every OpMode, appended to one file that persists across OpModes:
 * /sdcard/FIRST/data/heading_log.csv. Lets an autonomous run and the TeleOp that follows it be
 * read together (handoff saved, handoff taken / applied / failed, driver heading resets, IMU
 * fallback, Pinpoint read failures and recoveries, automatic Pinpoint corrections).
 *
 * <p>Columns: wall_time, opmode, t_s (OpMode time), event, pinpoint_deg, imu_deg, heading_deg
 * (the heading the OpMode uses), source (PINPOINT / IMU / NONE or -), detail. Angles in degrees;
 * NaN when unknown. Never throws: logging problems are ignored.
 */
public final class HeadingLog {
    private static final String FILE_NAME = "heading_log.csv";
    private static BufferedWriter writer;

    private HeadingLog() {
    }

    /** Appends one event. */
    public static synchronized void log(String opMode, double tSec, String event,
                                        double pinpointRad, double imuRad, double headingRad,
                                        String source, String detail) {
        try {
            if (writer == null) open();
            writer.write(String.format(Locale.US, "%s,%s,%.3f,%s,%.2f,%.2f,%.2f,%s,\"%s\"\n",
                    new SimpleDateFormat("yyyy-MM-dd HH:mm:ss.SSS", Locale.US).format(new Date()),
                    opMode, tSec, event, Math.toDegrees(pinpointRad), Math.toDegrees(imuRad),
                    Math.toDegrees(headingRad), source == null ? "-" : source,
                    detail == null ? "" : detail.replace('"', '\'')));
            writer.flush(); // events are rare; keep the file complete if the robot loses power
        } catch (IOException | RuntimeException e) {
            close();
        }
    }

    /** Closes the file (call when the OpMode ends; reopened automatically on the next log). */
    public static synchronized void close() {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException ignored) {
            // Nothing else to do.
        }
        writer = null;
    }

    private static void open() throws IOException {
        File dir = AppUtil.ROBOT_DATA_DIR;
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        File file = new File(dir, FILE_NAME);
        boolean isNew = !file.exists() || file.length() == 0;
        writer = new BufferedWriter(new FileWriter(file, true));
        if (isNew) {
            writer.write("wall_time,opmode,t_s,event,pinpoint_deg,imu_deg,heading_deg,source,"
                    + "detail\n");
        }
    }
}
