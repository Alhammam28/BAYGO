package com.baymax.baygo.teleop;

/** Stick shaping for smoother driving. */
public final class DriverInputs {
    private DriverInputs() {
    }

    /** Ignores small stick noise and rescales so the output still reaches 1. */
    public static double deadband(double value, double deadband) {
        if (Math.abs(value) < deadband) {
            return 0;
        }
        return Math.signum(value) * (Math.abs(value) - deadband) / (1 - deadband);
    }

    /** Finer control near the centre: exponent 1 is linear, 2 squared, 3 cubed. Keeps the sign. */
    public static double curve(double value, double exponent) {
        return Math.signum(value) * Math.pow(Math.abs(value), exponent);
    }

    /** Deadband followed by curve, the usual combination: {@code shape(stick, 0.05, 2)}. */
    public static double shape(double value, double deadband, double exponent) {
        return curve(deadband(value, deadband), exponent);
    }
}
