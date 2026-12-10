package com.baymax.baygo.shooting;

import com.baymax.baygo.geometry.MathUtil;

/** Turret angle helpers. Angles in radians, robot-relative, counter-clockwise positive. */
public final class TurretMath {
    private TurretMath() {
    }

    /**
     * The turret angle that points at {@code desired}, stays inside [min, max], and needs the
     * least rotation from {@code current}. Unreachable directions return the nearest limit.
     */
    public static double chooseAngle(double desired, double current, double min, double max) {
        double base = MathUtil.normalizeAngle(desired);
        double best = Double.NaN;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int turns = -3; turns <= 3; turns++) {
            double candidate = base + turns * 2 * Math.PI;
            if (candidate < min - 1e-9 || candidate > max + 1e-9) {
                continue;
            }
            double distance = Math.abs(candidate - current);
            if (distance < bestDistance) {
                bestDistance = distance;
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) {
            return best;
        }
        double toMin = Math.abs(MathUtil.angleDifference(min, base));
        double toMax = Math.abs(MathUtil.angleDifference(max, base));
        return toMin < toMax ? min : max;
    }
}
