package org.firstinspires.ftc.teamcode.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.launcher.FlywheelVoltageComp;
import org.firstinspires.ftc.teamcode.launcher.LaunchTuning;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Flywheel/uptake tuning: live Panels graphs, live-editable flywheel PIDF gains (Panels
 * Configurables), a scripted step test, and a CSV log on the Control Hub for offline analysis.
 *
 * <p>Uses only the flywheel, uptake, intake motors, indexBeam1 and the hub voltage sensor
 * (no drive, turret or vision).
 *
 * <p>Gamepad1: A flywheel on/off, d-pad up/down setpoint +/-FLYWHEEL_RPM_STEP, B uptake on/off
 * (forward only while the flywheel measures >= UPTAKE_MIN_FLYWHEEL_RPM, as in Main 2026),
 * RT/LT intake forward/reverse, X step test (X or A again aborts it).
 *
 * <p><b>Step test</b> (no balls; uptake and intake stay off), the same every run so gain sets
 * can be compared:
 * <ol>
 *   <li>SPINUP: 0 -> STEP_TARGET_RPM, held STEP_SPINUP_HOLD_SEC (spin-up from rest).
 *   <li>LOW: STEP_TARGET_RPM - STEP_DROP_RPM, held STEP_LOW_HOLD_SEC.
 *   <li>RECOVER: back to STEP_TARGET_RPM, held STEP_RECOVER_HOLD_SEC (like recovering from a
 *       shot's speed drop).
 *   <li>COAST: power 0 for STEP_COAST_SEC (the slowdown shows the flywheel's inertia and
 *       friction, so mass changes can be compared).
 * </ol>
 * Each row of the log has the test phase; tools/flywheel_step_report.py summarises them.
 *
 * <p>Gains: kP/kI/kD/kF start at Constants.FLYWHEEL_PIDF_* (or the hub's current values) and can
 * be edited in Panels while the OpMode runs; changes are applied immediately and logged. As in
 * Main 2026, the hub gets them multiplied by NOMINAL_VOLTS / filtered battery volts when
 * LaunchTuning.VOLTAGE_COMP_ENABLED (FlywheelVoltageComp), so tuned values carry over. Copy the
 * final values into Constants.FLYWHEEL_PIDF_*.
 *
 * <p>Log: /sdcard/FIRST/data/launcher_yyyyMMdd_HHmmss.csv (one row per loop).
 *
 * <p>Safety: if the flywheel is on but its encoder reads under ENCODER_FAULT_RPM for
 * ENCODER_FAULT_SEC, the flywheel is turned off (with no encoder feedback the velocity loop would
 * run it at full power). This also ends a step test.
 */
@Configurable
@Utility(name = "Launcher Tuning",
        description = "Flywheel/uptake PIDF tuning with Panels graphs, step test and CSV log")
public class LauncherTuning extends LinearOpMode {
    /** Flywheel velocity PIDF gains (hub units). Negative = not set yet (filled from the hub). */
    public static double kP = -1;
    public static double kI = -1;
    public static double kD = -1;
    public static double kF = -1;

    // ---- Step test (gamepad1 X) ----
    public static double STEP_TARGET_RPM = Constants.FLYWHEEL_DEFAULT_RPM;
    /** Size of the down/up step (RPM); shots drop the flywheel ~300-400 RPM. */
    public static double STEP_DROP_RPM = 300;
    public static double STEP_SPINUP_HOLD_SEC = 4.0;
    public static double STEP_LOW_HOLD_SEC = 2.0;
    public static double STEP_RECOVER_HOLD_SEC = 3.0;
    public static double STEP_COAST_SEC = 5.0;

    private static final double ENCODER_FAULT_RPM = 50;
    private static final double ENCODER_FAULT_SEC = 2.0;

    private enum Phase { NONE, SPINUP, LOW, RECOVER, COAST }

    @Override
    public void runOpMode() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        DcMotorEx uptake = hardwareMap.get(DcMotorEx.class, "uptake");
        DcMotorEx intakeLeft = hardwareMap.get(DcMotorEx.class, "intakeLeft");
        DcMotorEx intakeRight = hardwareMap.get(DcMotorEx.class, "intakeRight");
        DigitalChannel indexBeam1 = hardwareMap.get(DigitalChannel.class, "indexBeam1");
        indexBeam1.setMode(DigitalChannel.Mode.INPUT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        // Same directions and modes as RobotHardware.
        configure(flywheel, DcMotorSimple.Direction.REVERSE, DcMotor.ZeroPowerBehavior.FLOAT);
        configure(uptake, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        configure(intakeLeft, DcMotorSimple.Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
        configure(intakeRight, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);

        // Start from the tuned gains in Constants (or the hub's current gains if tuning is off),
        // unless they were already set in Panels.
        PIDFCoefficients hub = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        if (kP < 0 || kI < 0 || kD < 0 || kF < 0) {
            if (Constants.FLYWHEEL_USE_TUNED_PIDF) {
                kP = Constants.FLYWHEEL_PIDF_P;
                kI = Constants.FLYWHEEL_PIDF_I;
                kD = Constants.FLYWHEEL_PIDF_D;
                kF = Constants.FLYWHEEL_PIDF_F;
            } else {
                kP = hub.p;
                kI = hub.i;
                kD = hub.d;
                kF = hub.f;
            }
        }
        double[] applied = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        double appliedScale = Double.NaN;
        FlywheelVoltageComp voltageComp = new FlywheelVoltageComp();

        telemetry.addLine("Launcher Tuning: flywheel, uptake and intake only.");
        telemetry.addData("Hub PIDF at INIT", "P %.3f I %.3f D %.3f F %.3f",
                hub.p, hub.i, hub.d, hub.f);
        telemetry.addLine("GP1: A flywheel, dpad U/D setpoint, B uptake, RT/LT intake,");
        telemetry.addLine("X step test (no balls; X or A aborts).");
        telemetry.addLine("Edit kP/kI/kD/kF in Panels > Configurables while running.");
        telemetry.update();

        BufferedWriter log = null;
        String logPath = "(not open)";
        try {
            waitForStart();
            if (isStopRequested()) return;

            try {
                File dir = AppUtil.ROBOT_DATA_DIR;
                //noinspection ResultOfMethodCallIgnored
                dir.mkdirs();
                File file = new File(dir, "launcher_"
                        + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date())
                        + ".csv");
                log = new BufferedWriter(new FileWriter(file));
                log.write("t_s,flywheel_on,setpoint_rpm,actual_rpm,error_rpm,flywheel_amps,"
                        + "battery_v,uptake_on,uptake_cmd_rpm,uptake_rpm,ball,intake_power,"
                        + "kP,kI,kD,kF,test,phase,phase_s,pidf_scale\n");
                logPath = file.getAbsolutePath();
            } catch (IOException e) {
                logPath = "LOG FAILED: " + e.getMessage();
            }

            boolean flywheelOn = false;
            boolean uptakeOn = false;
            double setpointRpm = Constants.FLYWHEEL_DEFAULT_RPM;
            boolean prevA = false, prevB = false, prevUp = false, prevDown = false, prevX = false;
            double noSpeedSec = 0;
            String fault = "";
            ElapsedTime clock = new ElapsedTime();
            double lastSec = 0, lastFlushSec = 0, lastPidfSec = -1;
            Phase phase = Phase.NONE;
            double phaseSec = 0;
            int testNumber = 0;
            String lastTestResult = "-";

            while (opModeIsActive()) {
                double now = clock.seconds();
                double dt = now - lastSec;
                lastSec = now;

                // Gains edited in Panels, times the battery-voltage multiplier (as in Main 2026).
                double volts = battery.getVoltage();
                voltageComp.addSample(volts, dt);
                double scale = LaunchTuning.VOLTAGE_COMP_ENABLED
                        ? FlywheelVoltageComp.scale(LaunchTuning.NOMINAL_VOLTS,
                        voltageComp.getFilteredVolts())
                        : 1.0;
                boolean gainsChanged = kP != applied[0] || kI != applied[1]
                        || kD != applied[2] || kF != applied[3];
                boolean scaleChanged = Double.isNaN(appliedScale)
                        || (Math.abs(scale - appliedScale) > Constants.FLYWHEEL_PIDF_MIN_SCALE_CHANGE
                        && now - lastPidfSec >= Constants.FLYWHEEL_PIDF_UPDATE_MIN_SEC);
                if ((gainsChanged || scaleChanged) && kP >= 0 && kI >= 0 && kD >= 0 && kF >= 0) {
                    flywheel.setVelocityPIDFCoefficients(kP * scale, kI * scale, kD * scale,
                            kF * scale);
                    applied = new double[]{kP, kI, kD, kF};
                    appliedScale = scale;
                    lastPidfSec = now;
                }

                // Step test: X starts it; X or A aborts it.
                boolean xPressed = gamepad1.x && !prevX;
                boolean aPressed = gamepad1.a && !prevA;
                if (phase != Phase.NONE && (xPressed || aPressed)) {
                    lastTestResult = "test " + testNumber + " ABORTED in " + phase;
                    phase = Phase.NONE;
                    flywheelOn = false;
                    aPressed = false; // the press only aborts
                } else if (phase == Phase.NONE && xPressed) {
                    testNumber++;
                    phase = Phase.SPINUP;
                    phaseSec = 0;
                    uptakeOn = false;
                    flywheelOn = false; // after the test the flywheel stays off
                    fault = "";
                    noSpeedSec = 0;
                }
                if (phase != Phase.NONE) {
                    phaseSec += dt;
                    Phase next = phase;
                    if (phase == Phase.SPINUP && phaseSec >= STEP_SPINUP_HOLD_SEC) next = Phase.LOW;
                    else if (phase == Phase.LOW && phaseSec >= STEP_LOW_HOLD_SEC) next = Phase.RECOVER;
                    else if (phase == Phase.RECOVER && phaseSec >= STEP_RECOVER_HOLD_SEC) next = Phase.COAST;
                    else if (phase == Phase.COAST && phaseSec >= STEP_COAST_SEC) {
                        lastTestResult = "test " + testNumber + " done";
                        next = Phase.NONE;
                    }
                    if (next != phase) {
                        phase = next;
                        phaseSec = 0;
                    }
                }
                boolean testing = phase != Phase.NONE;

                if (!testing) {
                    if (aPressed) {
                        flywheelOn = !flywheelOn;
                        fault = "";
                        noSpeedSec = 0;
                    }
                    if (gamepad1.b && !prevB) uptakeOn = !uptakeOn;
                    if (gamepad1.dpad_up && !prevUp) setpointRpm += Constants.FLYWHEEL_RPM_STEP;
                    if (gamepad1.dpad_down && !prevDown) setpointRpm -= Constants.FLYWHEEL_RPM_STEP;
                }
                prevA = gamepad1.a;
                prevB = gamepad1.b;
                prevX = gamepad1.x;
                prevUp = gamepad1.dpad_up;
                prevDown = gamepad1.dpad_down;
                setpointRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, setpointRpm));

                double actualRpm = flywheel.getVelocity() * 60.0 / Constants.FLYWHEEL_TICKS_PER_REV;

                double commandedRpm;
                switch (phase) {
                    case SPINUP:
                    case RECOVER:
                        commandedRpm = STEP_TARGET_RPM;
                        break;
                    case LOW:
                        commandedRpm = STEP_TARGET_RPM - STEP_DROP_RPM;
                        break;
                    case COAST:
                        commandedRpm = 0;
                        break;
                    default:
                        commandedRpm = flywheelOn ? setpointRpm : 0;
                        break;
                }
                commandedRpm = Math.max(0, Math.min(Constants.FLYWHEEL_MAX_RPM, commandedRpm));

                // Encoder fault check: commanded on, but no measured speed.
                if (commandedRpm > 0 && Math.abs(actualRpm) < ENCODER_FAULT_RPM) {
                    noSpeedSec += dt;
                    if (noSpeedSec > ENCODER_FAULT_SEC) {
                        flywheelOn = false;
                        if (testing) {
                            lastTestResult = "test " + testNumber + " STOPPED (encoder fault)";
                            phase = Phase.NONE;
                            testing = false;
                        }
                        commandedRpm = 0;
                        fault = String.format(Locale.US,
                                "FLYWHEEL STOPPED: encoder read < %.0f RPM for %.1f s while on. "
                                        + "Check the flywheel encoder cable (Control Hub motor port 3).",
                                ENCODER_FAULT_RPM, ENCODER_FAULT_SEC);
                    }
                } else {
                    noSpeedSec = 0;
                }

                if (commandedRpm > 0) {
                    flywheel.setVelocity(commandedRpm * Constants.FLYWHEEL_TICKS_PER_REV / 60.0);
                } else {
                    flywheel.setPower(0);
                }

                // Uptake: same forward interlock as Main 2026; off during a step test.
                boolean uptakeAllowed = !testing && flywheelOn
                        && actualRpm >= Constants.UPTAKE_MIN_FLYWHEEL_RPM;
                double uptakeCmdRpm = uptakeOn && uptakeAllowed
                        ? Constants.UPTAKE_MAX_RPM * Constants.UPTAKE_DEFAULT_SPEED_PERCENT / 100.0
                        : 0;
                if (uptakeCmdRpm > 0) {
                    uptake.setVelocity(uptakeCmdRpm * Constants.UPTAKE_TICKS_PER_REV / 60.0);
                } else {
                    uptake.setPower(0);
                }

                double intakePower = testing ? 0 : gamepad1.right_trigger - gamepad1.left_trigger;
                if (Math.abs(intakePower) < Constants.TRIGGER_DEADBAND) intakePower = 0;
                intakeLeft.setPower(intakePower);
                intakeRight.setPower(intakePower);

                double uptakeRpm = uptake.getVelocity() * 60.0 / Constants.UPTAKE_TICKS_PER_REV;
                double amps = flywheel.getCurrent(CurrentUnit.AMPS);
                boolean ball = indexBeam1.getState() == Constants.INDEX_BEAM_BALL_STATE;
                boolean wheelOn = commandedRpm > 0;

                if (log != null) {
                    try {
                        log.write(String.format(Locale.US,
                                "%.3f,%d,%.0f,%.1f,%.1f,%.2f,%.2f,%d,%.0f,%.1f,%d,%.2f,%.4f,%.4f,%.4f,%.4f,"
                                        + "%d,%s,%.3f,%.3f\n",
                                now, wheelOn ? 1 : 0, commandedRpm, actualRpm,
                                commandedRpm - actualRpm, amps, volts, uptakeOn ? 1 : 0,
                                uptakeCmdRpm, uptakeRpm, ball ? 1 : 0, intakePower,
                                applied[0], applied[1], applied[2], applied[3],
                                testing ? testNumber : 0, testing ? phase.name() : "",
                                testing ? phaseSec : 0.0, appliedScale));
                        if (now - lastFlushSec > 1.0) {
                            log.flush();
                            lastFlushSec = now;
                        }
                    } catch (IOException e) {
                        logPath = "LOG WRITE FAILED: " + e.getMessage();
                        log = null;
                    }
                }

                // Plain numbers so Panels can graph them.
                if (!fault.isEmpty()) telemetry.addLine(fault);
                telemetry.addData("Step test", testing
                        ? String.format(Locale.US, "test %d %s %.1f s (X or A aborts)",
                        testNumber, phase, phaseSec)
                        : "X to start (" + lastTestResult + ")");
                telemetry.addData("Flywheel setpoint (RPM)", commandedRpm);
                telemetry.addData("Flywheel actual (RPM)", (double) Math.round(actualRpm));
                telemetry.addData("Flywheel error (RPM)", (double) Math.round(commandedRpm - actualRpm));
                telemetry.addData("Flywheel current (A)", amps);
                telemetry.addData("Battery (V)", volts);
                telemetry.addData("Uptake cmd (RPM)", uptakeCmdRpm);
                telemetry.addData("Uptake actual (RPM)", (double) Math.round(uptakeRpm));
                telemetry.addData("Ball", ball ? 1.0 : 0.0);
                telemetry.addData("Uptake", uptakeOn
                        ? (uptakeAllowed ? "ON" : "ON (BLOCKED: flywheel < "
                        + (int) Constants.UPTAKE_MIN_FLYWHEEL_RPM + " RPM or step test)") : "OFF");
                telemetry.addData("Applied PIDF", "P %.3f I %.3f D %.3f F %.3f x %.3f (battery)",
                        applied[0], applied[1], applied[2], applied[3], appliedScale);
                telemetry.addData("Log", logPath);
                telemetry.update();
            }
        } finally {
            flywheel.setPower(0);
            uptake.setPower(0);
            intakeLeft.setPower(0);
            intakeRight.setPower(0);
            if (log != null) {
                try {
                    log.close();
                } catch (IOException ignored) {
                    // Nothing else to do at stop.
                }
            }
        }
    }

    private static void configure(DcMotorEx motor, DcMotorSimple.Direction direction,
                                  DcMotor.ZeroPowerBehavior zeroPower) {
        motor.setPower(0);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(zeroPower);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }
}
