package com.baymax.baygo.drive;

import com.baymax.baygo.geometry.Vector2d;

/**
 * Moves the robot. Inputs are robot-relative (+x forward, +y left, +turn counter-clockwise) and
 * measured as a fraction of full power.
 */
public interface Drivetrain {
    /**
     * Command from the path follower. Turning has priority, then the correction that keeps the
     * robot on the path, then driving along it; everything is scaled to stay within maxPower.
     */
    void runFollower(Vector2d correction, Vector2d drive, double turn, double maxPower);

    /** Command from the driver. Translation and turn are scaled together so the sticks feel linear. */
    void runTeleOp(Vector2d translation, double turn, double maxPower);

    void stop();
}
