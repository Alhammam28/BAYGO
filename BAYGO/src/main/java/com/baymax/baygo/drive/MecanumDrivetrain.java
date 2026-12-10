package com.baymax.baygo.drive;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Vector2d;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Four-motor mecanum drivetrain with power caching and voltage compensation. */
public class MecanumDrivetrain implements Drivetrain, WheelPowered {
    private static final double VOLTAGE_READ_INTERVAL = 0.5;

    private final MecanumConstants constants;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final double[] lastPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final VoltageSensor voltageSensor;
    private double voltage = 12.0;
    private double lastVoltageRead = Double.NEGATIVE_INFINITY;
    private final DcMotorSimple.Direction[] appliedDirections = new DcMotorSimple.Direction[4];

    public MecanumDrivetrain(HardwareMap hardwareMap, MecanumConstants constants) {
        this.constants = constants;
        motors[MecanumKinematics.FRONT_LEFT] = setUpMotor(hardwareMap, constants.frontLeftName, constants.frontLeftDirection);
        motors[MecanumKinematics.BACK_LEFT] = setUpMotor(hardwareMap, constants.backLeftName, constants.backLeftDirection);
        motors[MecanumKinematics.FRONT_RIGHT] = setUpMotor(hardwareMap, constants.frontRightName, constants.frontRightDirection);
        motors[MecanumKinematics.BACK_RIGHT] = setUpMotor(hardwareMap, constants.backRightName, constants.backRightDirection);
        appliedDirections[MecanumKinematics.FRONT_LEFT] = constants.frontLeftDirection;
        appliedDirections[MecanumKinematics.BACK_LEFT] = constants.backLeftDirection;
        appliedDirections[MecanumKinematics.FRONT_RIGHT] = constants.frontRightDirection;
        appliedDirections[MecanumKinematics.BACK_RIGHT] = constants.backRightDirection;
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        if (constants.bulkReads) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }
    }

    private static DcMotorEx setUpMotor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }

    @Override
    public void runFollower(Vector2d correction, Vector2d drive, double turn, double maxPower) {
        double scale = constants.voltageCompensation ? voltageScale() : 1;
        setWheelPowers(MecanumKinematics.followerPowers(
                correction.times(scale), drive.times(scale), turn * scale, maxPower, constants.strafeMultiplier));
    }

    @Override
    public void runTeleOp(Vector2d translation, double turn, double maxPower) {
        double scale = constants.teleOpVoltageCompensation ? voltageScale() : 1;
        setWheelPowers(MecanumKinematics.teleOpPowers(
                translation.times(scale), turn * scale, maxPower, constants.strafeMultiplier));
    }

    @Override
    public void stop() {
        setWheelPowers(new double[4]);
    }

    /** Sets wheel powers directly: {front left, back left, front right, back right}. Used by the tuners. */
    @Override
    public void setWheelPowers(double[] powers) {
        applyDirections();
        for (int i = 0; i < 4; i++) {
            // A NaN power would reach the motor controller as garbage: treat it as stop.
            double power = Double.isNaN(powers[i]) ? 0 : MathUtil.clamp(powers[i], -1, 1);
            boolean changed = Double.isNaN(lastPowers[i])
                    || Math.abs(power - lastPowers[i]) > constants.powerCachingThreshold
                    || (power == 0 && lastPowers[i] != 0);
            if (changed) {
                motors[i].setPower(power);
                lastPowers[i] = power;
            }
        }
    }

    /** A direction changed on the dashboard (Drive/frontLeftDirection...) applies at once. */
    private void applyDirections() {
        DcMotorSimple.Direction[] wanted = {
                constants.frontLeftDirection, constants.backLeftDirection,
                constants.frontRightDirection, constants.backRightDirection};
        int[] order = {MecanumKinematics.FRONT_LEFT, MecanumKinematics.BACK_LEFT,
                MecanumKinematics.FRONT_RIGHT, MecanumKinematics.BACK_RIGHT};
        for (int k = 0; k < 4; k++) {
            int i = order[k];
            if (wanted[k] != null && wanted[k] != appliedDirections[i]) {
                motors[i].setDirection(wanted[k]);
                appliedDirections[i] = wanted[k];
                lastPowers[i] = Double.NaN;
            }
        }
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        for (DcMotorEx motor : motors) {
            motor.setZeroPowerBehavior(behavior);
        }
    }

    /** Battery voltage, read at most twice a second because every read costs loop time. */
    public double getVoltage() {
        double now = System.nanoTime() * 1e-9;
        if (now - lastVoltageRead > VOLTAGE_READ_INTERVAL) {
            double reading = voltageSensor.getVoltage();
            if (reading > 1) {
                voltage = reading;
            }
            lastVoltageRead = now;
        }
        return voltage;
    }

    /** Motor by index: {@link MecanumKinematics#FRONT_LEFT} and friends. */
    public DcMotorEx getMotor(int index) {
        return motors[index];
    }

    public MecanumConstants getConstants() {
        return constants;
    }

    private double voltageScale() {
        return constants.nominalVoltage / getVoltage();
    }
}
