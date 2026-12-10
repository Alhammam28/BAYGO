package com.baymax.baygo.mechanisms;

import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.control.PIDFController;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.shooting.TurretMath;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Motor-driven turret with position control. Angles are robot-relative radians, 0 = robot front,
 * counter-clockwise positive. {@link #aim} always takes the shortest way that respects the limits.
 * One or more motors, each with its own direction (dashboard: Turret/motors/motorN/reversed).
 */
public class Turret {
    public static class Config {
        /** The turret motor(s). */
        public final MotorGroup.Config motors = new MotorGroup.Config().motor("turret");
        /** Encoder ticks per turret turn. R2: 1620 rpm Yellow Jacket (103.8 ticks) through 14T to 139T. */
        @Tune(help = "Encoder ticks per turret turn (R2: 103.8 x 139 / 14)")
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
            ticksPerTurretRevolution = ticks;
            return this;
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

    /** @param resetEncoder true in autonomous INIT (turret pointing forward); false in TeleOp so it keeps counting */
    public Turret(HardwareMap hardwareMap, Config config, boolean resetEncoder) {
        this.config = config;
        motors = FtcMotors.group(hardwareMap, config.motors);
        controller = new PIDFController(config.pidf).setStaticRamp(Math.toRadians(2));
        if (motors.isAvailable() && resetEncoder) {
            motors.resetEncoders();
        }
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
        if (!motors.isAvailable()) {
            return;
        }
        double now = System.nanoTime() * 1e-9;
        double dt = Double.isNaN(lastTime) ? 0.02 : MathUtil.clamp(now - lastTime, 1e-3, 0.1);
        lastTime = now;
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
}
