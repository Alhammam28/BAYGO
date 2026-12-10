package com.baymax.baygo.drive;

/** A drivetrain whose wheels can be driven one at a time (motor and direction checks). */
public interface WheelPowered {
    /** {front left, back left, front right, back right}, -1 to 1. */
    void setWheelPowers(double[] powers);
}
