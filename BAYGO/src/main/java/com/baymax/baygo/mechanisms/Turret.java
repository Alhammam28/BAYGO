package com.baymax.baygo.mechanisms;

import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.control.PIDFController;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.PartInfo;
import com.baymax.baygo.shooting.TurretMath;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Motor-driven turret with position control. Angles are robot-relative radians, 0 = robot front,
 * counter-clockwise positive. {@link #aim} always takes the shortest way that respects the limits.
 * One or more motors, each with its own direction (dashboard: Turret/motors/motorN/reversed).
 * Zero and travel limits can be set by hand on the robot ({@link Calibratable}: free it, turn it to
 * each end, mark it; "BAYGO 14 - Zero &amp; Limits").
 */
public class Turret implements Calibratable {
    public static class Config implements PartInfo {
        /** The turret motor(s). */
        public final MotorGroup.Config motors = new MotorGroup.Config().motor("turret");
        @Tune(help = "The motor and its gearbox (CUSTOM: type ticksPerTurretRevolution yourself)")
        public MotorModel motorModel = MotorModel.CUSTOM;
        @Tune(min = 0.001, step = 0.001, help = "Turret turns per motor turn after the motor's gearbox (14T pinion on a 139T ring: 14 / 139)")
        public double gearRatio = 1;
        /** Encoder ticks per turret turn. R2: 1620 rpm Yellow Jacket (103.8 ticks) through 14T to 139T. */
        @Tune(help = "Encoder ticks per turret turn (set from motorModel and gearRatio unless CUSTOM)")
        public double ticksPerTurretRevolution = 103.8 * 139.0 / 14.0;
        /** Turret angle when the encoder was reset (point it forward before INIT). */
        @Tune(degrees = true, help = "Turret angle when the encoder was reset")
        public double startAngle = 0;
        /** Travel limits; keep the wires safe. */
        @Tune(degrees = true, help = "Travel limit (keeps the wires safe)")
        public double minAngle = -Math.PI;
        @Tune(degrees = true, help = "Travel limit (keeps the wires safe)")
        public double maxAngle = Math.PI;
        /** Power per radian of error, damping, and a small push against friction. */
        public final PIDFCoefficients pidf = new PIDFCoefficients(1.5, 0, 0.08, 0.06);
        @Tune(min = 0, max = 1, step = 0.05)
        public double maxPower = 0.8;
        @Tune(degrees = true, min = 0, help = "On target when closer than this")
        public double tolerance = Math.toRadians(1.5);

        /** The turret motor (replaces the default "turret"). */
        public Config motor(String name, DcMotorSimple.Direction motorDirection) {
            motors.clearMotors().motor(name, motorDirection);
            return this;
        }

        /** One more motor for the same turret. */
        public Config addMotor(String name, DcMotorSimple.Direction motorDirection) {
            motors.motor(name, motorDirection);
            return this;
        }

        public Config ticksPerTurretRevolution(double ticks) {
            motorModel = MotorModel.CUSTOM;
            ticksPerTurretRevolution = ticks;
            return this;
        }

        /**
         * The motor and the gearing to the turret, for example
         * {@code model(MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0)} for a 14T pinion on a 139T ring.
         */
        public Config model(MotorModel model, double turretTurnsPerMotorTurn) {
            motorModel = model;
            gearRatio = turretTurnsPerMotorTurn;
            applyModel();
            return this;
        }

        /** Works out ticksPerTurretRevolution from the motor model (nothing for CUSTOM). */
        public void applyModel() {
            if (motorModel != null && !motorModel.isCustom() && gearRatio > 0) {
                ticksPerTurretRevolution = motorModel.ticksPerOutputTurn(gearRatio);
            }
        }

        @Override
        public Map<String, Object> partInfo() {
            Map<String, Object> info = new LinkedHashMap<>();
            MotorModel model = motorModel == null ? MotorModel.CUSTOM : motorModel;
            info.put("motor", model.isCustom() ? "custom" : model.label);
            if (!model.isCustom()) {
                info.put("gearing to the turret", String.format(Locale.US, "%.2f : 1", 1 / gearRatio));
                info.put("top speed", String.format(Locale.US, "%.0f deg/s", model.freeRpm * gearRatio * 6));
                info.put("stall torque at the turret", String.format(Locale.US, "%.2f N m", model.stallTorqueNm / gearRatio));
            }
            info.put("ticks per turret turn", String.format(Locale.US, "%.1f", ticksPerTurretRevolution));
            info.put("limits", String.format(Locale.US, "%.1f to %.1f deg", Math.toDegrees(Math.min(minAngle, maxAngle)),
                    Math.toDegrees(Math.max(minAngle, maxAngle))));
            info.put("motors", motors.namesText());
            return info;
        }

        public Config limits(double min, double max) {
            minAngle = min;
            maxAngle = max;
            return this;
        }

        public Config pidf(double p, double i, double d, double f) {
            pidf.set(p, i, d, f);
            return this;
        }

        public Config maxPower(double power) {
            maxPower = power;
            return this;
        }
    }

    private final Config config;
    private final MotorGroup motors;
    private final PIDFController controller;
    private double targetAngle;
    private double lastTime = Double.NaN;
    private double power;
    private boolean free;
    /** Ends marked by hand in this run (they move with the robot when the zero is set). */
    private boolean lowerMarked;
    private boolean upperMarked;

    /** @param resetEncoder true in autonomous INIT (turret pointing forward); false in TeleOp so it keeps counting */
    public Turret(HardwareMap hardwareMap, Config config, boolean resetEncoder) {
        this(FtcMotors.group(hardwareMap, config.motors), config);
        if (motors.isAvailable() && resetEncoder) {
            motors.resetEncoders();
        }
        targetAngle = getAngle();
    }

    /** With any motors (tests, simulations). */
    public Turret(MotorGroup motors, Config config) {
        this.config = config;
        this.motors = motors;
        config.applyModel();
        controller = new PIDFController(config.pidf).setStaticRamp(Math.toRadians(2));
        targetAngle = getAngle();
    }

    public boolean isAvailable() {
        return motors.isAvailable();
    }

    /** Current turret angle (radians, robot-relative). */
    public double getAngle() {
        if (!motors.isAvailable()) {
            return targetAngle;
        }
        return config.startAngle + motors.getPosition() / config.ticksPerTurretRevolution * 2 * Math.PI;
    }

    /** Point at a robot-relative direction, for example BaygoRobot.turretAngleToHive(). */
    public void aim(double robotRelativeAngle) {
        targetAngle = TurretMath.chooseAngle(robotRelativeAngle, getAngle(), config.minAngle, config.maxAngle);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public boolean isOnTarget() {
        return Math.abs(targetAngle - getAngle()) <= config.tolerance;
    }

    /** Runs the position controller. Call every loop. */
    public void update() {
        config.applyModel();
        if (!motors.isAvailable()) {
            return;
        }
        double now = System.nanoTime() * 1e-9;
        double dt = Double.isNaN(lastTime) ? 0.02 : MathUtil.clamp(now - lastTime, 1e-3, 0.1);
        lastTime = now;
        if (free) {
            power = 0;
            motors.setPower(0);
            targetAngle = getAngle();
            return;
        }
        double output = controller.calculate(targetAngle - getAngle(), dt);
        power = MathUtil.clamp(output, -config.maxPower, config.maxPower);
        motors.setPower(power);
    }

    /** Power sent to the motor in the last update. */
    public double getPower() {
        return power;
    }

    public Config getConfig() {
        return config;
    }

    /** The motors (for the direction check). */
    public MotorGroup getMotors() {
        return motors;
    }

    public void stop() {
        power = 0;
        motors.setPower(0);
    }

    // ---------------------------------------------------------------- zero and limits (Calibratable)

    @Override
    public String unit() {
        return "deg";
    }

    /** Degrees. */
    @Override
    public double position() {
        return Math.toDegrees(getAngle());
    }

    @Override
    public double lowerLimit() {
        return Math.toDegrees(Math.min(config.minAngle, config.maxAngle));
    }

    @Override
    public double upperLimit() {
        return Math.toDegrees(Math.max(config.minAngle, config.maxAngle));
    }

    /** true: motor off and coasting, turn the turret by hand (the encoder keeps counting). */
    @Override
    public void setFree(boolean makeFree) {
        free = makeFree;
        if (makeFree) {
            power = 0;
            motors.setPower(0);
            motors.setBrake(false);
        } else {
            motors.setBrake(config.motors.brake);
            targetAngle = getAngle();
            controller.reset();
        }
    }

    @Override
    public boolean isFree() {
        return free;
    }

    /**
     * The turret points at startAngle now (forward): the encoder is reset here. Ends marked by hand
     * in this run stay at the same places on the robot, so the order of zero and ends does not matter.
     */
    @Override
    public void zeroHere() {
        double shift = config.startAngle - getAngle();
        motors.resetEncoders();
        if (lowerMarked) {
            config.minAngle += shift;
        }
        if (upperMarked) {
            config.maxAngle += shift;
        }
        targetAngle = config.startAngle;   // known after the reset: no stale read right after it
        controller.reset();
    }

    /** This end of travel becomes a limit (right = clockwise = the lower one). */
    @Override
    public void setLimitHere(boolean upper) {
        double here = getAngle();
        if (upper) {
            config.maxAngle = here;
            upperMarked = true;
        } else {
            config.minAngle = here;
            lowerMarked = true;
        }
        if (config.minAngle > config.maxAngle) {
            double swap = config.minAngle;
            config.minAngle = config.maxAngle;
            config.maxAngle = swap;
            boolean marked = lowerMarked;
            lowerMarked = upperMarked;
            upperMarked = marked;
        }
    }

    @Override
    public void forgetMarks() {
        lowerMarked = false;
        upperMarked = false;
    }

    /** Turns with a stick inside the limits (stick -1 to 1, about 90 degrees per second at full stick). */
    @Override
    public void jog(double stick, double dt) {
        if (Math.abs(stick) < 0.05) {
            return;
        }
        if (free) {
            setFree(false);
        }
        targetAngle = MathUtil.clamp(targetAngle + stick * Math.toRadians(90) * dt,
                Math.min(config.minAngle, config.maxAngle), Math.max(config.minAngle, config.maxAngle));
    }

    @Override
    public String[] calibrationFields() {
        return new String[] {"minAngle", "maxAngle"};
    }
}
