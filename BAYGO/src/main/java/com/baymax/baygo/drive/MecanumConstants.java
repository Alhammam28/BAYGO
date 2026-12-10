package com.baymax.baygo.drive;

import com.baymax.baygo.dashboard.Tune;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Settings for a four-motor mecanum drivetrain. */
public class MecanumConstants {
    @Tune(hidden = true)
    public String frontLeftName = "frontLeft";
    @Tune(hidden = true)
    public String backLeftName = "backLeft";
    @Tune(hidden = true)
    public String frontRightName = "frontRight";
    @Tune(hidden = true)
    public String backRightName = "backRight";
    @Tune(help = "Flip it if this wheel spins backwards (BAYGO 1 - Motor Directions checks it)")
    public DcMotorSimple.Direction frontLeftDirection = DcMotorSimple.Direction.REVERSE;
    @Tune(help = "Flip it if this wheel spins backwards")
    public DcMotorSimple.Direction backLeftDirection = DcMotorSimple.Direction.REVERSE;
    @Tune(help = "Flip it if this wheel spins backwards")
    public DcMotorSimple.Direction frontRightDirection = DcMotorSimple.Direction.FORWARD;
    @Tune(help = "Flip it if this wheel spins backwards")
    public DcMotorSimple.Direction backRightDirection = DcMotorSimple.Direction.FORWARD;

    /** Forward top speed divided by strafe top speed. Measured by the BAYGO velocity tuner. */
    @Tune(help = "Forward top speed / strafe top speed (Velocity Tuner)", min = 0.5, max = 3, step = 0.02)
    public double strafeMultiplier = 1.2;
    /** Scale follower power by nominalVoltage / battery voltage so tuning holds as the battery drains. */
    public boolean voltageCompensation = true;
    public boolean teleOpVoltageCompensation = false;
    public double nominalVoltage = 12.0;
    /** Skip motor writes that change the power by less than this (saves loop time). */
    public double powerCachingThreshold = 0.005;
    /** Turn on automatic bulk reads for every hub (faster loops). */
    @Tune(live = false)
    public boolean bulkReads = true;

    public MecanumConstants frontLeft(String name, DcMotorSimple.Direction direction) {
        frontLeftName = name;
        frontLeftDirection = direction;
        return this;
    }

    public MecanumConstants backLeft(String name, DcMotorSimple.Direction direction) {
        backLeftName = name;
        backLeftDirection = direction;
        return this;
    }

    public MecanumConstants frontRight(String name, DcMotorSimple.Direction direction) {
        frontRightName = name;
        frontRightDirection = direction;
        return this;
    }

    public MecanumConstants backRight(String name, DcMotorSimple.Direction direction) {
        backRightName = name;
        backRightDirection = direction;
        return this;
    }

    public MecanumConstants strafeMultiplier(double multiplier) {
        strafeMultiplier = multiplier;
        return this;
    }

    public MecanumConstants voltageCompensation(boolean enabled, double nominal) {
        voltageCompensation = enabled;
        nominalVoltage = nominal;
        return this;
    }

    public MecanumConstants teleOpVoltageCompensation(boolean enabled) {
        teleOpVoltageCompensation = enabled;
        return this;
    }

    public MecanumConstants bulkReads(boolean enabled) {
        bulkReads = enabled;
        return this;
    }
}
