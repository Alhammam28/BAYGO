package com.baymax.baygo.drive;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.PartInfo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/** Settings for a four-motor mecanum drivetrain. */
public class MecanumConstants implements PartInfo {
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

    /** The drive motors (for the free speed shown on the dashboard's Hardware tab; the follower does not use it). */
    @Tune(help = "The drive motors and their gearbox (shown on the Hardware tab)")
    public MotorModel motorModel = MotorModel.CUSTOM;
    @Tune(min = 0, max = 8, step = 0.01, help = "Wheel diameter, inches (goBILDA GripForce mecanum: 104 mm = 4.09 in)")
    public double wheelDiameter = 0;
    @Tune(min = 0.01, step = 0.01, help = "Wheel turns per motor turn after the motor's gearbox (1 = direct)")
    public double wheelGearRatio = 1;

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

    /** The drive motors and wheels, for example {@code motors(MotorModel.GOBILDA_435_RPM, 104 / 25.4, 1)}. */
    public MecanumConstants motors(MotorModel model, double wheelDiameterInches, double wheelTurnsPerMotorTurn) {
        motorModel = model;
        wheelDiameter = wheelDiameterInches;
        wheelGearRatio = wheelTurnsPerMotorTurn;
        return this;
    }

    /** Forward speed with no load (in/s) from the motor and wheel, or NaN when unknown. Real top speed is lower. */
    public double freeSpeed() {
        return motorModel == null ? Double.NaN : motorModel.wheelSpeed(wheelDiameter, wheelGearRatio);
    }

    @Override
    public Map<String, Object> partInfo() {
        Map<String, Object> info = new LinkedHashMap<>();
        MotorModel model = motorModel == null ? MotorModel.CUSTOM : motorModel;
        info.put("motors", model.isCustom() ? "custom" : "4 x " + model.label);
        if (wheelDiameter > 0) {
            info.put("wheels", String.format(Locale.US, "%.2f in (%.0f mm)", wheelDiameter, wheelDiameter * 25.4));
        }
        if (!Double.isNaN(freeSpeed())) {
            info.put("free speed (no load)", String.format(Locale.US, "%.1f in/s", freeSpeed()));
            info.put("ticks per wheel turn", String.format(Locale.US, "%.1f", model.ticksPerOutputTurn(wheelGearRatio)));
        }
        info.put("strafe multiplier", String.format(Locale.US, "%.2f", strafeMultiplier));
        info.put("names", frontLeftName + ", " + backLeftName + ", " + frontRightName + ", " + backRightName);
        return info;
    }
}
