package org.firstinspires.ftc.teamcode.launcher;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Battery-voltage compensation for the flywheel's hub velocity PIDF. Pure logic, no hardware.
 *
 * <p>The hub's PIDF output is a duty cycle (fraction of battery voltage), so the same gains push
 * the flywheel faster on a fresh battery and slower on a sagging one. 2026-11-28 logs: holding
 * speed, the flywheel sat +67 RPM above setpoint at 12.0-12.5 V and -12 RPM below at under
 * 11.5 V; 77% of shots at 12.0-12.5 V hit an over-speed flywheel, 32% under 11.5 V an
 * under-speed one. Multiplying all four gains by NOMINAL_VOLTS / battery volts makes the loop
 * act as if it always had NOMINAL_VOLTS available.
 *
 * <p>The battery reading is low-pass filtered (FLYWHEEL_VOLTAGE_FILTER_SEC) so the brief sag of
 * each shot or spin-up doesn't make the gains jitter.
 */
public class FlywheelVoltageComp {
    private double filteredVolts = Double.NaN;

    /** Adds a battery reading taken dtSec after the previous one. Ignores invalid readings. */
    public void addSample(double volts, double dtSec) {
        if (!Double.isFinite(volts) || volts < 1.0) return;
        if (Double.isNaN(filteredVolts) || dtSec <= 0) {
            if (Double.isNaN(filteredVolts)) filteredVolts = volts;
            return;
        }
        double alpha = dtSec / (Constants.FLYWHEEL_VOLTAGE_FILTER_SEC + dtSec);
        filteredVolts += alpha * (volts - filteredVolts);
    }

    /** Filtered battery voltage (NaN until the first valid reading). */
    public double getFilteredVolts() {
        return filteredVolts;
    }

    /**
     * Gain multiplier nominalVolts / volts, clamped to [FLYWHEEL_PIDF_SCALE_MIN, MAX]; 1.0 if the
     * voltage is unknown.
     */
    public static double scale(double nominalVolts, double volts) {
        if (!Double.isFinite(volts) || volts < 1.0 || !Double.isFinite(nominalVolts)) return 1.0;
        double s = nominalVolts / volts;
        return Math.max(Constants.FLYWHEEL_PIDF_SCALE_MIN,
                Math.min(Constants.FLYWHEEL_PIDF_SCALE_MAX, s));
    }
}
