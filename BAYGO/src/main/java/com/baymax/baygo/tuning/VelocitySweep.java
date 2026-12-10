package com.baymax.baygo.tuning;

import com.baymax.baygo.hardware.VoltageSource;
import com.baymax.baygo.mechanisms.VelocityMechanism;

import java.util.Locale;

/**
 * Feedforward for a shooter, an intake or a kicker: runs it at several powers, waits for each
 * speed to settle and fits power = kS + kV x rpm (at 12 V). Call {@link #update} every loop until
 * it returns true; then kV() and kS() go into the config, and kP is added on the graph.
 */
public final class VelocitySweep {
    public double[] powers = {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
    public double settleSeconds = 1.2;
    public double measureSeconds = 0.5;

    private final VelocityMechanism mechanism;
    private final VoltageSource battery;
    private FlywheelFit fit;
    private int step = -1;
    private double stepStart;
    private double rpmSum;
    private double voltSum;
    private int samples;
    private boolean done;
    private String message = "";

    public VelocitySweep(VelocityMechanism mechanism, VoltageSource battery) {
        this.mechanism = mechanism;
        this.battery = battery == null ? VoltageSource.NOMINAL : battery;
    }

    public void start(double now) {
        fit = new FlywheelFit(mechanism.getConfig().nominalVoltage);
        step = 0;
        stepStart = now;
        rpmSum = 0;
        voltSum = 0;
        samples = 0;
        done = false;
        message = "power " + powers[0];
    }

    /** One step (it also runs the mechanism's update); true when finished (motors off). */
    public boolean update(double now) {
        if (done || step < 0) {
            return true;
        }
        double power = powers[step];
        mechanism.setPower(power);
        mechanism.update();
        double elapsed = now - stepStart;
        if (elapsed >= settleSeconds) {
            rpmSum += Math.abs(mechanism.getRpm());
            voltSum += battery.volts();
            samples++;
        }
        if (elapsed >= settleSeconds + measureSeconds) {
            if (samples > 0) {
                fit.add(power, voltSum / samples, rpmSum / samples);
                message = String.format(Locale.US, "power %.1f: %.0f rpm", power, rpmSum / samples);
            }
            step++;
            stepStart = now;
            rpmSum = 0;
            voltSum = 0;
            samples = 0;
            if (step >= powers.length) {
                done = true;
                mechanism.setPower(0);
                mechanism.update();
                message = fit.size() >= 3 ? fit.summary() : "too few speeds measured: check the encoder";
                return true;
            }
        }
        return false;
    }

    public void cancel() {
        done = true;
        mechanism.setPower(0);
        mechanism.update();
    }

    public boolean isValid() {
        return fit != null && fit.size() >= 3 && fit.kV() > 0;
    }

    public double kV() {
        return fit.kV();
    }

    public double kS() {
        return fit.kS();
    }

    public String getMessage() {
        return message;
    }
}
