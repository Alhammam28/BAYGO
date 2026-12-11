package com.baymax.baygo.drive;

/**
 * A drivetrain that knows how fast its wheels turn (from the drive motor encoders) and can scale
 * its power down for a moment. The slip detector compares the wheels with the odometry and eases
 * the power while they spin on the mat.
 */
public interface WheelSpeeds {
    /**
     * Surface speed of each wheel in inches per second, positive when the wheel pushes the robot
     * forward: {front left, back left, front right, back right}. Null when unknown (no wheel size or
     * motor model set).
     */
    double[] getWheelSpeeds();

    /** Multiplies every follower and TeleOp power from now on (1 = normal, 0.7 = 70 %). */
    void setPowerScale(double scale);

    double getPowerScale();
}
