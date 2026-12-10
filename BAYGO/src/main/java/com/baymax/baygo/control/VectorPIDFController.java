package com.baymax.baygo.control;

import com.baymax.baygo.geometry.Vector2d;

/** PIDF controller for a 2D error, such as "how far is the robot from the path". */
public class VectorPIDFController {
    private static final double MAX_INTEGRAL_OUTPUT = 0.3;

    private final PIDFCoefficients gains;
    private double staticRamp = 0.25;
    private Vector2d integral = Vector2d.ZERO;

    public VectorPIDFController(PIDFCoefficients gains) {
        this.gains = gains;
    }

    public PIDFCoefficients getGains() {
        return gains;
    }

    /** Error size (inches) over which the F term grows from zero to its full value. */
    public VectorPIDFController setStaticRamp(double errorSize) {
        staticRamp = Math.max(1e-9, errorSize);
        return this;
    }

    /**
     * @param error     target minus current position
     * @param errorRate rate of change of the error (usually minus the robot velocity)
     */
    public Vector2d calculate(Vector2d error, Vector2d errorRate, double dt) {
        if (gains.i != 0 && dt > 0) {
            integral = integral.plus(error.times(dt));
            double limit = MAX_INTEGRAL_OUTPUT / Math.abs(gains.i);
            double size = integral.norm();
            if (size > limit) {
                integral = integral.times(limit / size);
            }
        } else {
            integral = Vector2d.ZERO;
        }
        double distance = error.norm();
        Vector2d staticPush = distance > 1e-9
                ? error.times(gains.f * Math.min(1, distance / staticRamp) / distance)
                : Vector2d.ZERO;
        return error.times(gains.p)
                .plus(integral.times(gains.i))
                .plus(errorRate.times(gains.d))
                .plus(staticPush);
    }

    public void reset() {
        integral = Vector2d.ZERO;
    }
}
