package com.baymax.baygo.mechanisms;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.PartInfo;
import com.baymax.baygo.hardware.VoltageSource;
import com.baymax.baygo.util.Clock;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Speed control for anything that spins: a shooter, an intake, a kicker, a conveyor. One or more
 * motors ({@link MotorGroup}), each with its own direction.
 * <p>VELOCITY: power = feedforward (kS + kV rpm + kA rpm/s) + PID on the RPM error, scaled for the
 * battery so it holds as the battery drains. The speed stays the same when a ball loads the
 * roller. POWER: plain power (the simplest intake). {@link #run(double)} works the same in both, so
 * the mode can be switched on the dashboard without touching the code. Optional jam protection
 * ({@link #setJamGuard}): a stuck roller runs backwards for a moment.
 * <pre>
 * VelocityMechanism intake = new VelocityMechanism(hardwareMap, BaygoConfig.INTAKE);
 * intake.run(1);        // in (-1 out, 0 off)
 * intake.update();      // every loop
 * </pre>
 */
public class VelocityMechanism {
    public enum Control {
        /** Plain power: run(x) sends x times runPower. */
        POWER,
        /** RPM control: run(x) holds x times runRpm. */
        VELOCITY
    }

    public static class Config implements PartInfo {
        public final MotorGroup.Config motors = new MotorGroup.Config();
        @Tune(help = "The motor and its gearbox (CUSTOM: type ticksPerRevolution yourself)")
        public MotorModel motorModel = MotorModel.CUSTOM;
        @Tune(min = 1, help = "Encoder ticks per motor turn (set from motorModel unless CUSTOM; goBILDA: 28 bare, 145.1 for 1150 rpm, 103.8 for 1620 rpm)")
        public double ticksPerRevolution = 28;
        @Tune(min = 0.01, help = "Output turns per motor turn (1 = direct drive)")
        public double gearRatio = 1;
        @Tune(help = "POWER: plain power. VELOCITY: holds the RPM under load")
        public Control control = Control.VELOCITY;
        @Tune(min = -1, max = 1, step = 0.05, help = "POWER: power for run(1)")
        public double runPower = 1;
        @Tune(min = 0, step = 50, help = "VELOCITY: RPM for run(1)")
        public double runRpm = 3000;
        @Tune(min = 0, max = 0.3, step = 0.005, help = "Power that just starts it turning")
        public double kS = 0.03;
        @Tune(min = 0, step = 0.000005, help = "Power per RPM: about 1 / the RPM at full power (12 V)")
        public double kV = 1.0 / 5800;
        @Tune(min = 0, step = 0.000001, help = "Power per RPM/s while speeding up")
        public double kA = 0;
        @Tune(min = 0, step = 0.00005, help = "Power per RPM of error")
        public double kP = 0.0006;
        @Tune(min = 0, step = 0.00001, help = "Fixes a steady speed error slowly")
        public double kI = 0;
        @Tune(min = 0, step = 0.000005, help = "Damps the speed error")
        public double kD = 0;
        @Tune(min = 0, help = "Speed-up limit for the target (RPM/s). 0 = none")
        public double maxAcceleration = 0;
        @Tune(min = 0, help = "At speed within this many RPM")
        public double tolerance = 75;
        @Tune(min = 0, max = 0.95, step = 0.05, help = "Smooths the measured RPM: 0 = raw, 0.9 = very smooth")
        public double smoothing = 0.3;
        @Tune(help = "Scale the power by 12 V / battery voltage")
        public boolean voltageCompensation = true;
        @Tune(min = 8, max = 14, step = 0.1)
        public double nominalVoltage = 12;
        @Tune(min = 0, max = 1, step = 0.05)
        public double maxPower = 1;
        @Tune(help = "Too fast: push back (false: just coast down, for flywheels)")
        public boolean pushBack = false;

        public Config motor(String name) {
            motors.motor(name);
            return this;
        }

        public Config motor(String name, boolean reversed) {
            motors.motor(name, reversed);
            return this;
        }

        public Config motor(String name, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction direction) {
            motors.motor(name, direction);
            return this;
        }

        public Config encoder(int motorNumber, boolean reversed) {
            motors.encoder(motorNumber, reversed);
            return this;
        }

        /** Encoder ticks per motor turn and output turns per motor turn. */
        public Config ticks(double ticksPerMotorTurn, double outputTurnsPerMotorTurn) {
            motorModel = MotorModel.CUSTOM;
            ticksPerRevolution = ticksPerMotorTurn;
            gearRatio = outputTurnsPerMotorTurn;
            return this;
        }

        /**
         * A motor from the list and the gearing after it (output turns per motor turn, 1 = direct):
         * sets the ticks and a starting kV (1 / top speed at the output).
         */
        public Config model(MotorModel model, double outputTurnsPerMotorTurn) {
            motorModel = model;
            gearRatio = outputTurnsPerMotorTurn;
            applyModel();
            if (!model.isCustom()) {
                kV = model.kV(outputTurnsPerMotorTurn);
            }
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
            info.put("gearing after the motor", String.format(Locale.US, "%.2f : 1", 1 / gearRatio));
            if (!model.isCustom()) {
                info.put("top speed at the output", String.format(Locale.US, "%.0f rpm", model.freeRpm * gearRatio));
                info.put("starting kV", String.format(Locale.US, "%.6f", model.kV(gearRatio)));
            }
            info.put("control", control.name());
            info.put("motors", motors.namesText());
            return info;
        }

        /** Plain power: run(1) sends {@code power}. */
        public Config power(double power) {
            control = Control.POWER;
            runPower = power;
            return this;
        }

        /** RPM control: run(1) holds {@code rpm}. */
        public Config velocity(double rpm) {
            control = Control.VELOCITY;
            runRpm = rpm;
            return this;
        }

        public Config feedforward(double staticPower, double powerPerRpm, double powerPerRpmPerSecond) {
            kS = staticPower;
            kV = powerPerRpm;
            kA = powerPerRpmPerSecond;
            return this;
        }

        public Config pid(double p, double i, double d) {
            kP = p;
            kI = i;
            kD = d;
            return this;
        }

        public Config tolerance(double rpm) {
            tolerance = rpm;
            return this;
        }

        public Config pushBack(boolean push) {
            pushBack = push;
            return this;
        }

        public Config brake(boolean brakeAtZero) {
            motors.brake(brakeAtZero);
            return this;
        }
    }

    /** The integral term alone never adds more than this much power. */
    private static final double MAX_INTEGRAL_OUTPUT = 0.3;

    private final MotorGroup motors;
    private final Config config;
    private final Clock clock;
    private final VoltageSource battery;
    private StallGuard jamGuard;
    private double currentReadPeriod = 0.1;

    private boolean openLoop;
    private double openPower;
    private double runFraction;
    private boolean usingRun;
    private double targetRpm;
    private double referenceRpm;
    private double referenceAcceleration;
    private double rpm;
    private double power;
    private double integral;
    private double previousError = Double.NaN;
    private double lastTime = Double.NaN;
    private double current;
    private double lastCurrentRead = Double.NEGATIVE_INFINITY;
    private boolean smoothingStarted;
    private double notTurningSince = Double.NaN;
    private String warning = "";

    /** On the robot: the motors of {@code config} and the hub's battery voltage. */
    public VelocityMechanism(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, Config config) {
        this(FtcMotors.group(hardwareMap, config.motors), config, Clock.SYSTEM, FtcMotors.battery(hardwareMap));
    }

    public VelocityMechanism(MotorGroup motors, Config config, Clock clock, VoltageSource battery) {
        this.motors = motors;
        this.config = config;
        config.applyModel();
        this.clock = clock;
        this.battery = battery == null ? VoltageSource.NOMINAL : battery;
    }

    public boolean isAvailable() {
        return motors.isAvailable();
    }

    /** Unjams by itself when the motors pull too much current for too long (intakes, kickers). */
    public VelocityMechanism setJamGuard(StallGuard guard) {
        jamGuard = guard;
        return this;
    }

    /** How often the motor current is read for the jam guard (seconds; each read costs loop time). */
    public VelocityMechanism setCurrentReadPeriod(double seconds) {
        currentReadPeriod = Math.max(0.02, seconds);
        return this;
    }

    // ---------------------------------------------------------------- commands

    /**
     * -1 to 1: 1 = forward (intake in, shooter on), -1 = backwards, 0 = off. POWER control sends
     * fraction x runPower, VELOCITY control holds fraction x runRpm.
     */
    public void run(double fraction) {
        openLoop = false;
        usingRun = true;
        runFraction = MathUtil.clamp(fraction, -1, 1);
    }

    /** Holds this speed (RPM of the output; negative = backwards). */
    public void setTargetRpm(double newTarget) {
        openLoop = false;
        usingRun = false;
        targetRpm = newTarget;
    }

    /** Plain power (-1 to 1) until the next run / setTargetRpm. */
    public void setPower(double newPower) {
        openLoop = true;
        openPower = MathUtil.clamp(newPower, -1, 1);
    }

    public void stop() {
        run(0);
        update();
    }

    // ---------------------------------------------------------------- every loop

    /** Runs the controller. Call every loop. */
    public void update() {
        double now = clock.seconds();
        double dt = Double.isNaN(lastTime) ? 0.02 : MathUtil.clamp(now - lastTime, 1e-3, 0.1);
        lastTime = now;
        config.applyModel();
        if (!motors.isAvailable()) {
            return;
        }
        double raw = motors.getVelocity() / Math.max(1e-9, config.ticksPerRevolution) * 60.0 * config.gearRatio;
        double smoothing = MathUtil.clamp(config.smoothing, 0, 0.95);
        rpm = smoothingStarted ? smoothing * rpm + (1 - smoothing) * raw : raw;
        smoothingStarted = true;

        double output;
        if (openLoop) {
            output = openPower;
            resetLoop();
        } else if (config.control == Control.POWER && usingRun) {
            output = runFraction * config.runPower;
            targetRpm = 0;
            resetLoop();
        } else {
            if (usingRun) {
                targetRpm = runFraction * config.runRpm;
            }
            output = velocityPower(dt);
        }
        output = MathUtil.clamp(output, -MathUtil.clamp(config.maxPower, 0, 1), MathUtil.clamp(config.maxPower, 0, 1));
        if (jamGuard != null && jamGuard.enabled) {
            readCurrent(now, output);
            output = jamGuard.filter(now, output, current);
        }
        power = output;
        motors.setPower(output);
        checkTurning(now);
    }

    /** VELOCITY control at high power without turning: no encoder, or motors against each other. */
    private void checkTurning(double now) {
        boolean velocityControl = !openLoop && !(config.control == Control.POWER && usingRun);
        boolean stuck = velocityControl && Math.abs(power) >= 0.6
                && Math.abs(rpm) < Math.max(50, 0.1 * Math.abs(targetRpm)) && !isUnjamming();
        if (!stuck) {
            notTurningSince = Double.NaN;
            if (velocityControl && Math.abs(rpm) > 100) {
                warning = "";
            }
            return;
        }
        if (Double.isNaN(notTurningSince)) {
            notTurningSince = now;
        } else if (now - notTurningSince > 1.0 && warning.isEmpty()) {
            warning = "high power but the encoder shows no speed: no encoder cable in the measuring motor's port, "
                    + "the motors turn against each other (run the direction check), or it is jammed";
            BaygoDashboard.log(warning);
        }
    }

    private double velocityPower(double dt) {
        double previousReference = referenceRpm;
        if (config.maxAcceleration > 0) {
            double step = config.maxAcceleration * dt;
            referenceRpm += MathUtil.clamp(targetRpm - referenceRpm, -step, step);
        } else {
            referenceRpm = targetRpm;
        }
        referenceAcceleration = (referenceRpm - previousReference) / dt;
        if (referenceRpm == 0) {
            resetLoop();
            return 0;
        }
        double error = referenceRpm - rpm;
        if (config.kI != 0) {
            double limit = MAX_INTEGRAL_OUTPUT / Math.abs(config.kI);
            integral = MathUtil.clamp(integral + error * dt, -limit, limit);
        } else {
            integral = 0;
        }
        double derivative = Double.isNaN(previousError) ? 0 : (error - previousError) / dt;
        previousError = error;
        double feedforward = config.kS * Math.signum(referenceRpm) + config.kV * referenceRpm
                + config.kA * referenceAcceleration;
        double scale = config.voltageCompensation ? config.nominalVoltage / Math.max(6, battery.volts()) : 1;
        double output = (feedforward + config.kP * error + config.kI * integral + config.kD * derivative) * scale;
        if (!config.pushBack) {
            // Never drive against the way it is meant to spin: a fast flywheel just coasts down.
            output = referenceRpm > 0 ? Math.max(0, output) : Math.min(0, output);
        }
        return output;
    }

    private void resetLoop() {
        integral = 0;
        previousError = Double.NaN;
        referenceRpm = targetRpm;
        referenceAcceleration = 0;
    }

    private void readCurrent(double now, double output) {
        if (now - lastCurrentRead < currentReadPeriod) {
            return;
        }
        lastCurrentRead = now;
        double reading = output == 0 ? 0 : motors.getCurrent();
        current = Double.isNaN(reading) ? 0 : reading;
    }

    // ---------------------------------------------------------------- reading

    /** Measured speed of the output, RPM (smoothed). */
    public double getRpm() {
        return rpm;
    }

    /** The speed it is holding (0 in POWER control). */
    public double getTargetRpm() {
        return targetRpm;
    }

    public double getPower() {
        return power;
    }

    /** Last motor current read for the jam guard, amps. */
    public double getCurrent() {
        return current;
    }

    /** VELOCITY: within tolerance of a non-zero target. POWER: running. */
    public boolean isAtSpeed() {
        if (config.control == Control.POWER && usingRun) {
            return runFraction != 0;
        }
        return targetRpm != 0 && Math.abs(targetRpm - rpm) <= config.tolerance;
    }

    /** Empty, or what looks wrong (for telemetry). */
    public String getWarning() {
        return warning;
    }

    public int getJams() {
        return jamGuard == null ? 0 : jamGuard.getJams();
    }

    public boolean isUnjamming() {
        return jamGuard != null && jamGuard.isUnjamming(clock.seconds());
    }

    public MotorGroup getMotors() {
        return motors;
    }

    public Config getConfig() {
        return config;
    }

    /** "2980 / 3000 rpm (power 0.55)" for telemetry. */
    public String status() {
        if (!motors.isAvailable()) {
            return "MISSING " + motors.getMissing();
        }
        if (config.control == Control.POWER && usingRun) {
            return String.format(Locale.US, "power %.2f, %.0f rpm%s", power, rpm, isUnjamming() ? " UNJAMMING" : "");
        }
        return String.format(Locale.US, "%.0f / %.0f rpm (power %.2f)%s", rpm, targetRpm, power, isUnjamming() ? " UNJAMMING" : "");
    }

    /** Speed, target and power on the dashboard graph, under {@code name}/... */
    public void show(String name) {
        if (!BaygoDashboard.isRunning() || !motors.isAvailable()) {
            return;
        }
        BaygoDashboard.put(name + "/rpm", rpm);
        BaygoDashboard.put(name + "/target", targetRpm);
        BaygoDashboard.put(name + "/power", power);
        if (jamGuard != null) {
            BaygoDashboard.put(name + "/current", current);
            BaygoDashboard.put(name + "/jams", getJams());
        }
    }
}
