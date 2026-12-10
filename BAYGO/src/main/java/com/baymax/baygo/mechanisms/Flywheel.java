package com.baymax.baygo.mechanisms;

import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.control.VelocityController;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.PartInfo;
import com.baymax.baygo.hardware.VoltageSource;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Flywheel speed control in RPM, with one or more motors (each with its own direction, flippable
 * on the dashboard: Flywheel/motors/motorN/reversed). Default: BAYGO control (feedforward + PID,
 * battery compensated), every gain live-tunable from the dashboard. HUB uses the hub's own
 * velocity PIDF instead (needs an encoder on every motor). Missing motors are skipped, so OpModes
 * still run on a robot without the shooter wired.
 */
public class Flywheel {
    public enum Control {
        /** Feedforward + PID in this code, compensated for battery voltage (recommended). */
        BAYGO,
        /** The hub's built-in velocity PIDF ({@link Config#hubPidf}). */
        HUB
    }

    public static class Config implements PartInfo {
        /** The flywheel motors: up to 4, each with its own direction. */
        public final MotorGroup.Config motors = new MotorGroup.Config().motor("flywheel").brake(false);
        @Tune(help = "The motor and its gearbox (CUSTOM: type ticksPerRevolution yourself)")
        public MotorModel motorModel = MotorModel.CUSTOM;
        @Tune(live = false, help = "Encoder ticks per motor turn (set from motorModel unless CUSTOM; goBILDA bare motor: 28)")
        public double ticksPerRevolution = 28;
        @Tune(help = "Flywheel turns per motor turn (1 for direct drive)")
        public double gearRatio = 1;
        @Tune(help = "Within this many RPM of the target counts as at speed", min = 0)
        public double readyTolerance = 75;
        @Tune(help = "BAYGO: feedforward + PID here. HUB: the hub's velocity PIDF")
        public Control control = Control.BAYGO;
        @Tune(help = "Power per RPM: about 1 / the RPM at full power", min = 0, step = 0.000005)
        public double kV = 1.0 / 5800;
        @Tune(help = "Power that just starts the wheel turning", min = 0, max = 0.3, step = 0.005)
        public double kS = 0.03;
        @Tune(help = "Power per RPM of error", min = 0, step = 0.00005)
        public double kP = 0.0006;
        @Tune(help = "Fixes a steady speed error slowly", min = 0, step = 0.00001)
        public double kI = 0;
        @Tune(help = "Damps the speed error", min = 0, step = 0.000005)
        public double kD = 0;
        @Tune(help = "Smooths the measured RPM: 0 = raw, 0.9 = very smooth", min = 0, max = 0.95, step = 0.05)
        public double velocitySmoothing = 0.3;
        @Tune(help = "Scale power by 12 V / battery voltage")
        public boolean voltageCompensation = true;
        public double nominalVoltage = 12;
        @Tune(min = 0, max = 1, step = 0.05)
        public double maxPower = 1;
        /** HUB mode: the hub's velocity PIDF (REV units, F about 32767 / ticks per second at full speed). */
        public final PIDFCoefficients hubPidf = new PIDFCoefficients(1.2, 0.12, 0, 11.7);

        /** The flywheel motors by name, all FORWARD (replaces the motors set before). */
        public Config motors(String... names) {
            motors.clearMotors();
            for (String name : names) {
                motors.motor(name);
            }
            return this;
        }

        /** Directions of the motors given to motors(...), in the same order. */
        public Config directions(DcMotorSimple.Direction... motorDirections) {
            for (int i = 0; i < motorDirections.length && i < MotorGroup.MAX_MOTORS; i++) {
                motors.slot(i).reversed = motorDirections[i] == DcMotorSimple.Direction.REVERSE;
            }
            return this;
        }

        /** Adds one more motor (for example the second wheel of a double shooter). */
        public Config motor(String name, DcMotorSimple.Direction direction) {
            motors.motor(name, direction);
            return this;
        }

        public Config motor(String name, boolean reversed) {
            motors.motor(name, reversed);
            return this;
        }

        public Config ticksPerRevolution(double ticks) {
            motorModel = MotorModel.CUSTOM;
            ticksPerRevolution = ticks;
            return this;
        }

        /** A motor from the list (sets the ticks; kV stays as given in gains(...)). */
        public Config model(MotorModel model) {
            motorModel = model;
            applyModel();
            return this;
        }

        /** Takes ticksPerRevolution from the motor model (nothing for CUSTOM). */
        public void applyModel() {
            if (motorModel != null && !motorModel.isCustom()) {
                ticksPerRevolution = motorModel.ticksPerRevolution;
            }
        }

        @Override
        public Map<String, Object> partInfo() {
            Map<String, Object> info = new LinkedHashMap<>();
            MotorModel model = motorModel == null ? MotorModel.CUSTOM : motorModel;
            info.put("motor", model.isCustom() ? "custom" : model.label);
            info.put("ticks per motor turn", String.format(Locale.US, "%.1f", ticksPerRevolution));
            info.put("gearing to the wheel", String.format(Locale.US, "%.2f : 1", 1 / gearRatio));
            if (!model.isCustom()) {
                info.put("top speed of the wheel", String.format(Locale.US, "%.0f rpm", model.freeRpm * gearRatio));
            }
            info.put("kV now", String.format(Locale.US, "%.6f (1 / %.0f rpm)", kV, kV > 0 ? 1 / kV : 0));
            info.put("motors", motors.namesText());
            return info;
        }

        public Config gearRatio(double ratio) {
            gearRatio = ratio;
            return this;
        }

        public Config readyTolerance(double rpm) {
            readyTolerance = rpm;
            return this;
        }

        /** BAYGO control gains: feedforward kV (power per RPM), kS, and the PID on the RPM error. */
        public Config gains(double feedforwardV, double feedforwardS, double p, double i, double d) {
            control = Control.BAYGO;
            kV = feedforwardV;
            kS = feedforwardS;
            kP = p;
            kI = i;
            kD = d;
            return this;
        }

        /** Switches to the hub's velocity controller with these coefficients. */
        public Config velocityPidf(double p, double i, double d, double f) {
            control = Control.HUB;
            hubPidf.set(p, i, d, f);
            return this;
        }
    }

    private final Config config;
    private final MotorGroup motors;
    private final VelocityController controller = new VelocityController();
    private final VoltageSource battery;
    private double targetRpm;
    private double rpm;
    private double power;
    private double voltage = 12;
    private double lastUpdate = Double.NaN;
    private Control activeControl;
    private final double[] appliedHubPidf = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    public Flywheel(HardwareMap hardwareMap, Config config) {
        this.config = config;
        config.applyModel();
        motors = FtcMotors.group(hardwareMap, config.motors);
        battery = FtcMotors.battery(hardwareMap);
        applyMode();
    }

    /** False when none of the configured motors exist. */
    public boolean isAvailable() {
        return motors.isAvailable();
    }

    /** Sets the speed and runs the controller. Calling it every loop is all that is needed. */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
        update();
    }

    /** Runs the controller with the current target (use when the target is set once). */
    public void update() {
        if (!motors.isAvailable()) {
            return;
        }
        double now = System.nanoTime() * 1e-9;
        double dt = Double.isNaN(lastUpdate) ? 0.02 : MathUtil.clamp(now - lastUpdate, 1e-3, 0.1);
        lastUpdate = now;
        double raw = motors.getVelocity() / config.ticksPerRevolution * 60.0 * config.gearRatio;
        double smoothing = MathUtil.clamp(config.velocitySmoothing, 0, 0.95);
        rpm = smoothing * rpm + (1 - smoothing) * raw;
        if (activeControl != config.control) {
            applyMode();
        }
        if (config.control == Control.HUB) {
            applyHubPidf();
            double ticksPerSecond = targetRpm / 60.0 / config.gearRatio * config.ticksPerRevolution;
            for (int i = 0; i < MotorGroup.MAX_MOTORS; i++) {
                DcMotorEx motor = FtcMotors.dcMotor(motors.motor(i));
                if (motor == null) {
                    continue;
                }
                if (targetRpm <= 0) {
                    motor.setPower(0);
                } else {
                    motor.setVelocity(ticksPerSecond);
                }
            }
            power = targetRpm <= 0 ? 0 : Double.NaN;
            return;
        }
        voltage = battery.volts();
        double scale = config.voltageCompensation ? config.nominalVoltage / voltage : 1;
        double output = controller.calculate(targetRpm, rpm, dt, config.kV, config.kS,
                config.kP, config.kI, config.kD, scale, MathUtil.clamp(config.maxPower, 0, 1));
        motors.setPower(output);
        power = output;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Measured speed (smoothed). */
    public double getRpm() {
        return rpm;
    }

    /** Power sent to the motors (BAYGO control), NaN in HUB mode. */
    public double getPower() {
        return power;
    }

    public double getVoltage() {
        return voltage;
    }

    public boolean isAtSpeed() {
        return targetRpm > 0 && Math.abs(rpm - targetRpm) <= config.readyTolerance;
    }

    public void stop() {
        setTargetRpm(0);
    }

    public Config getConfig() {
        return config;
    }

    /** The motors (for the direction check). */
    public MotorGroup getMotors() {
        return motors;
    }

    private void applyMode() {
        activeControl = config.control;
        DcMotor.RunMode mode = activeControl == Control.HUB
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        for (int i = 0; i < MotorGroup.MAX_MOTORS; i++) {
            DcMotorEx motor = FtcMotors.dcMotor(motors.motor(i));
            if (motor != null) {
                motor.setMode(mode);
            }
        }
        appliedHubPidf[0] = Double.NaN;
        power = Double.NaN;
        controller.reset();
    }

    /** Sends the hub PIDF again whenever it was changed (for example from the dashboard). */
    private void applyHubPidf() {
        PIDFCoefficients pidf = config.hubPidf;
        if (pidf.p == appliedHubPidf[0] && pidf.i == appliedHubPidf[1] && pidf.d == appliedHubPidf[2] && pidf.f == appliedHubPidf[3]) {
            return;
        }
        for (int i = 0; i < MotorGroup.MAX_MOTORS; i++) {
            DcMotorEx motor = FtcMotors.dcMotor(motors.motor(i));
            if (motor != null) {
                motor.setVelocityPIDFCoefficients(pidf.p, pidf.i, pidf.d, pidf.f);
            }
        }
        appliedHubPidf[0] = pidf.p;
        appliedHubPidf[1] = pidf.i;
        appliedHubPidf[2] = pidf.d;
        appliedHubPidf[3] = pidf.f;
    }
}
