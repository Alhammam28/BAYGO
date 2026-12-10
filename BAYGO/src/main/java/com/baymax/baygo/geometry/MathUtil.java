package com.baymax.baygo.geometry;

/** Small math helpers shared by the whole library. Angles are radians. */
public final class MathUtil {
    private static final double TWO_PI = 2 * Math.PI;

    private MathUtil() {
    }

    /** Limits {@code value} to the range [min, max]. */
    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /** Wraps an angle into the range (-PI, PI]. */
    public static double normalizeAngle(double radians) {
        double wrapped = radians % TWO_PI;
        if (wrapped > Math.PI) {
            wrapped -= TWO_PI;
        } else if (wrapped <= -Math.PI) {
            wrapped += TWO_PI;
        }
        return wrapped;
    }

    /** Shortest signed rotation that turns {@code from} into {@code to}. */
    public static double angleDifference(double to, double from) {
        return normalizeAngle(to - from);
    }
}
