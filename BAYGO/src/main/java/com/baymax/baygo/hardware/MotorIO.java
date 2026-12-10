package com.baymax.baygo.hardware;

/**
 * One motor as BAYGO sees it, so the same mechanism code runs on the robot (an FTC DcMotorEx, see
 * {@link FtcMotors}) and in the laptop simulation. Reversing a motor flips its power and its
 * encoder together, like DcMotor.setDirection does.
 */
public interface MotorIO {
    /** Name in the robot configuration. */
    String name();

    /** -1 to 1, in this motor's direction. */
    void setPower(double power);

    /** Encoder ticks (0 when this port has no encoder). */
    double getPosition();

    /** Encoder ticks per second. */
    double getVelocity();

    /** Motor current, amps (NaN when unknown). Slow on a real hub: read it a few times a second. */
    double getCurrent();

    void setReversed(boolean reversed);

    /** true: brake at zero power. false: coast. */
    void setBrake(boolean brake);

    void resetEncoder();
}
