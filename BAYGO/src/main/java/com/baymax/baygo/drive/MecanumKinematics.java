package com.baymax.baygo.drive;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Vector2d;

/** Converts robot-relative commands into the four mecanum wheel powers. */
public final class MecanumKinematics {
    public static final int FRONT_LEFT = 0;
    public static final int BACK_LEFT = 1;
    public static final int FRONT_RIGHT = 2;
    public static final int BACK_RIGHT = 3;

    private MecanumKinematics() {
    }

    /**
     * Follower mixing: turn first, then correction, then drive, never above maxPower.
     *
     * @param strafeMultiplier extra wheel power needed to strafe as fast as the robot drives forward
     */
    public static double[] followerPowers(Vector2d correction, Vector2d drive, double turn,
                                          double maxPower, double strafeMultiplier) {
        double budget = MathUtil.clamp(maxPower, 0, 1);
        double turnPower = MathUtil.clamp(turn, -budget, budget);
        double remaining = budget - Math.abs(turnPower);

        Vector2d wheelCorrection = scaleStrafe(correction, strafeMultiplier);
        Vector2d wheelDrive = scaleStrafe(drive, strafeMultiplier);

        Vector2d translation;
        double correctionCost = cost(wheelCorrection);
        if (correctionCost >= remaining) {
            translation = correctionCost > 1e-9
                    ? wheelCorrection.times(remaining / correctionCost)
                    : Vector2d.ZERO;
        } else {
            double driveScale = largestScale(wheelCorrection, wheelDrive, remaining);
            translation = wheelCorrection.plus(wheelDrive.times(driveScale));
        }
        return mix(translation.x, translation.y, turnPower);
    }

    /** Driver mixing: translation and turn are scaled together (classic normalisation). */
    public static double[] teleOpPowers(Vector2d translation, double turn, double maxPower,
                                        double strafeMultiplier) {
        double forward = translation.x;
        double left = translation.y * strafeMultiplier;
        double total = Math.abs(forward) + Math.abs(left) + Math.abs(turn);
        double scale = MathUtil.clamp(maxPower, 0, 1) / Math.max(total, 1);
        return mix(forward * scale, left * scale, turn * scale);
    }

    /** Robot effort {forward, left, turn} produced by a set of wheel powers. */
    public static double[] robotEffort(double[] wheels) {
        double forward = (wheels[FRONT_LEFT] + wheels[BACK_LEFT] + wheels[FRONT_RIGHT] + wheels[BACK_RIGHT]) / 4;
        double left = (-wheels[FRONT_LEFT] + wheels[BACK_LEFT] + wheels[FRONT_RIGHT] - wheels[BACK_RIGHT]) / 4;
        double turn = (-wheels[FRONT_LEFT] - wheels[BACK_LEFT] + wheels[FRONT_RIGHT] + wheels[BACK_RIGHT]) / 4;
        return new double[] {forward, left, turn};
    }

    /** Wheel powers {front left, back left, front right, back right}. */
    public static double[] mix(double forward, double left, double turn) {
        double[] wheels = new double[4];
        wheels[FRONT_LEFT] = forward - left - turn;
        wheels[BACK_LEFT] = forward + left - turn;
        wheels[FRONT_RIGHT] = forward + left + turn;
        wheels[BACK_RIGHT] = forward - left + turn;
        return wheels;
    }

    private static Vector2d scaleStrafe(Vector2d vector, double strafeMultiplier) {
        return new Vector2d(vector.x, vector.y * strafeMultiplier);
    }

    /** Largest wheel power a translation needs on its own (exact for mecanum). */
    private static double cost(Vector2d vector) {
        return Math.abs(vector.x) + Math.abs(vector.y);
    }

    /** Largest s in [0, 1] with cost(base + s * extra) within budget; cost is convex, so bisection works. */
    private static double largestScale(Vector2d base, Vector2d extra, double budget) {
        if (cost(base.plus(extra)) <= budget) {
            return 1;
        }
        double low = 0;
        double high = 1;
        for (int i = 0; i < 30; i++) {
            double middle = (low + high) / 2;
            if (cost(base.plus(extra.times(middle))) <= budget) {
                low = middle;
            } else {
                high = middle;
            }
        }
        return low;
    }
}
