package com.baymax.baygo.control;

import com.baymax.baygo.geometry.MathUtil;

/**
 * PIDF controller for one value. F is a small push in the direction of the error that beats
 * static friction; it fades in over {@link #setStaticRamp(double)} so it never chatters at zero.
 */
public class PIDFController {
    /** The integral term alone never contributes more than this much power. */
    private static final double MAX_INTEGRAL_OUTPUT = 0.3;

    private final PIDFCoefficients gains;
    private double staticRamp = 1e-3;
    private double integral;
    private double previousError;
    private boolean hasPrevious;

    public PIDFController(PIDFCoefficients gains) {
        this.gains = gains;
    }

    public PIDFCoefficients getGains() {
        return gains;
    }

    /** Error size over which the F term grows from zero to its full value. */
    public PIDFController setStaticRamp(double errorSize) {
        staticRamp = Math.max(1e-9, errorSize);
        return this;
    }

    /** PIDF using a numerical derivative of the error. */
    public double calculate(double error, double dt) {
        double errorRate = hasPrevious && dt > 0 ? (error - previousError) / dt : 0;
        return calculate(error, errorRate, dt);
    }

    /** PIDF with a known rate of change of the error (for example from a velocity sensor). */
    public double calculate(double error, double errorRate, double dt) {
        previousError = error;
        hasPrevious = true;
        if (gains.i != 0 && dt > 0) {
            double limit = MAX_INTEGRAL_OUTPUT / Math.abs(gains.i);
            integral = MathUtil.clamp(integral + error * dt, -limit, limit);
        } else {
            integral = 0;
        }
        double staticPush = gains.f * MathUtil.clamp(error / staticRamp, -1, 1);
        return gains.p * error + gains.i * integral + gains.d * errorRate + staticPush;
    }

    public void reset() {
        integral = 0;
        previousError = 0;
        hasPrevious = false;
    }
}
