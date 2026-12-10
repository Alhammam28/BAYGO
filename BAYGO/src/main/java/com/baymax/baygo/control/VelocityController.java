package com.baymax.baygo.control;

import com.baymax.baygo.geometry.MathUtil;

/**
 * Speed control for a flywheel (or any spinning wheel). Feedforward does most of the work:
 * {@code kS + kV * target} is the power the wheel needs at that speed. A PID on the speed error
 * fixes what is left, and the result is scaled for the battery voltage so it holds as the battery
 * drains. Gains are passed in every call so they can be changed live from the dashboard.
 */
public final class VelocityController {
    /** The integral term alone never adds more than this much power. */
    private static final double MAX_INTEGRAL_OUTPUT = 0.3;

    private double integral;
    private double previousError = Double.NaN;

    /**
     * @param target       wanted speed (any unit, for example RPM); 0 or less stops the wheel
     * @param measured     measured speed (same unit)
     * @param dt           seconds since the last call
     * @param kV           power per unit of speed (about 1 / free speed)
     * @param kS           power that just overcomes friction
     * @param kP           power per unit of speed error
     * @param kI           integral gain
     * @param kD           derivative gain
     * @param voltageScale nominal voltage / battery voltage (1 to switch compensation off)
     * @param maxPower     output limit (0 to 1); the output is never negative (the wheel coasts down)
     */
    public double calculate(double target, double measured, double dt, double kV, double kS,
                            double kP, double kI, double kD, double voltageScale, double maxPower) {
        if (target <= 0) {
            reset();
            return 0;
        }
        double error = target - measured;
        if (kI != 0 && dt > 0) {
            double limit = MAX_INTEGRAL_OUTPUT / Math.abs(kI);
            integral = MathUtil.clamp(integral + error * dt, -limit, limit);
        } else {
            integral = 0;
        }
        double derivative = !Double.isNaN(previousError) && dt > 0 ? (error - previousError) / dt : 0;
        previousError = error;
        double power = kS + kV * target + kP * error + kI * integral + kD * derivative;
        return MathUtil.clamp(power * voltageScale, 0, maxPower);
    }

    public void reset() {
        integral = 0;
        previousError = Double.NaN;
    }
}
