package com.baymax.baygo.tuning;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Flywheel feedforward from a power sweep. At each steady speed the motor power (scaled to the
 * nominal battery voltage) is kS + kV * rpm, so a straight-line fit gives kV and kS directly.
 */
public final class FlywheelFit {
    private final List<double[]> points = new ArrayList<>();
    private final double nominalVoltage;

    public FlywheelFit(double nominalVoltage) {
        this.nominalVoltage = nominalVoltage;
    }

    /** One steady state: the power sent, the battery voltage and the measured speed. */
    public void add(double power, double voltage, double rpm) {
        if (rpm > 50) {
            points.add(new double[] {rpm, power * voltage / nominalVoltage});
        }
    }

    public int size() {
        return points.size();
    }

    public LinearFit fit() {
        return LinearFit.of(points);
    }

    public double kV() {
        return fit().slope;
    }

    public double kS() {
        return Math.max(0, fit().intercept);
    }

    /** Speed at full power and nominal voltage, rpm. */
    public double topSpeed() {
        LinearFit fit = fit();
        return (1 - Math.max(0, fit.intercept)) / fit.slope;
    }

    public String summary() {
        LinearFit fit = fit();
        return String.format(Locale.US, "kV %.3e, kS %.3f, R2 %.4f from %d speeds, top speed %.0f rpm",
                fit.slope, Math.max(0, fit.intercept), fit.rSquared, fit.count, topSpeed());
    }
}
