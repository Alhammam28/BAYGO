package com.baymax.baygo.mechanisms;

import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.control.PIDFController;
import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.PartInfo;
import com.baymax.baygo.util.Clock;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Position control for anything that goes to a position: a slide or lift (inches), an arm or a
 * pivot (degrees), a climber. One or more motors ({@link MotorGroup}), each with its own direction.
 * <p>Power = feedforward (gravity kG, kV / kA along a motion profile, kS) + PIDF on the position
 * error. Soft limits, a smooth motion profile (top speed and acceleration), rest at the bottom,
 * manual control with the stick, and homing against the bottom stop. Every value is live on the
 * dashboard. Pick the motor from {@link MotorModel} and BAYGO works out the ticks per inch or per
 * degree; the zero and the limits can be set on the robot ({@link Calibratable}, "BAYGO 14 - Zero &amp;
 * Limits").
 * <pre>
 * PositionMechanism lift = new PositionMechanism(hardwareMap, BaygoConfig.SLIDE);
 * lift.setTarget(20);      // inches
 * lift.update();           // every loop
 * </pre>
 */
public class PositionMechanism implements Calibratable {
    public enum Gravity {
        /** No gravity to hold (a turret, a slide lying flat). */
        NONE,
        /** A vertical slide or lift: kG is the same everywhere. */
        ELEVATOR,
        /** An arm: kG times the cosine of the angle (positions in degrees, level at levelAt). */
        ARM
    }

    public enum Mode {
        /** Motors off. */
        IDLE,
        /** Going to or holding the target. */
        HOLD,
        /** Power set directly with setPower(...). */
        OPEN_LOOP,
        /** Running down to the bottom stop to find zero. */
        HOMING
    }

    public static class Config implements PartInfo {
        public final MotorGroup.Config motors = new MotorGroup.Config();
        @Tune(help = "The motor and its gearbox (CUSTOM: type ticksPerUnit yourself)")
        public MotorModel motorModel = MotorModel.CUSTOM;
        @Tune(min = 0.001, step = 0.001, help = "Output turns per motor turn after the motor's gearbox (belts, gears, sprockets). 1 = direct")
        public double gearRatio = 1;
        @Tune(min = 0, step = 0.05, help = "Slide: spool or pulley diameter, inches (units are inches). 0 = arm or pivot (units are degrees)")
        public double spoolDiameter = 0;
        @Tune(min = 0, help = "Encoder ticks per unit: per inch for a slide, per degree for an arm (set from motorModel unless CUSTOM)")
        public double ticksPerUnit = 1;
        @Tune(help = "Position when the encoder reads 0: where it is at power-on or when the encoder is reset (units)")
        public double startPosition = 0;
        @Tune(help = "Lowest position allowed (units)")
        public double min = 0;
        @Tune(help = "Highest position allowed (units)")
        public double max = 30;
        /** Power per unit of error; D on the speed error; F pushes past friction near the target. */
        public final PIDFCoefficients pidf = new PIDFCoefficients(0.15, 0, 0.008, 0.03);
        @Tune(help = "NONE, ELEVATOR (vertical slide) or ARM (degrees)")
        public Gravity gravity = Gravity.NONE;
        @Tune(min = -1, max = 1, step = 0.01, help = "Power that holds it still against gravity (ARM: when level)")
        public double kG = 0;
        @Tune(help = "ARM: the position (degrees) where the arm is level")
        public double levelAt = 0;
        @Tune(min = 0, step = 0.001, help = "Power per unit/s of the motion profile speed")
        public double kV = 0;
        @Tune(min = 0, step = 0.0001, help = "Power per unit/s^2 of the motion profile acceleration")
        public double kA = 0;
        @Tune(min = 0, max = 0.5, step = 0.01, help = "Power that overcomes friction while moving")
        public double kS = 0;
        @Tune(min = 0, help = "Motion profile top speed (units/s). 0 = no profile: jump to the target")
        public double maxVelocity = 0;
        @Tune(min = 0, help = "Motion profile acceleration (units/s^2)")
        public double maxAcceleration = 0;
        @Tune(min = 0, help = "At the target when closer than this (units)")
        public double tolerance = 0.5;
        @Tune(min = 0, max = 1, step = 0.05)
        public double maxPower = 1;
        @Tune(min = 0, max = 1, step = 0.05, help = "Power limit going down (a heavy slide falls by itself)")
        public double maxDownPower = 1;
        @Tune(help = "At the bottom with the target at the bottom: motors off (no buzzing, cool motors)")
        public boolean restAtBottom = true;
        @Tune(min = 0, help = "Manual control: units/s at full stick")
        public double manualSpeed = 20;
        @Tune(min = 0, max = 1, step = 0.05, help = "Homing: power toward the bottom stop")
        public double homingPower = 0.3;
        @Tune(min = 0.05, max = 2, step = 0.05, help = "Homing: stopped this long at the bottom means found (s)")
        public double homingStallSeconds = 0.25;
        @Tune(min = 0.5, max = 10, step = 0.5, help = "Homing gives up after this long (s)")
        public double homingTimeout = 3;
        @Tune(min = 0, max = 5, step = 0.25,
                help = "Pushing hard without moving for this long: motors off to protect them (blocked, hard stop, motors fighting). 0 = off")
        public double stallSeconds = 1.0;

        /** Adds a motor (FORWARD). Up to 4. */
        public Config motor(String name) {
            motors.motor(name);
            return this;
        }

        /** Adds a motor; reversed = true for the one that must turn the other way. */
        public Config motor(String name, boolean reversed) {
            motors.motor(name, reversed);
            return this;
        }

        public Config motor(String name, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction direction) {
            motors.motor(name, direction);
            return this;
        }

        /** Which motor's encoder measures it (1 to 4, 0 = average) and whether it counts backwards. */
        public Config encoder(int motorNumber, boolean reversed) {
            motors.encoder(motorNumber, reversed);
            return this;
        }

        public Config ticksPerUnit(double ticks) {
            motorModel = MotorModel.CUSTOM;
            ticksPerUnit = ticks;
            return this;
        }

        /**
         * A slide on a spool: inches. {@code ticksPerMotorTurn} from the motor (goBILDA 312 rpm:
         * 537.7), {@code gearRatio} spool turns per motor turn, and the spool diameter in inches.
         */
        public Config spool(double ticksPerMotorTurn, double gearRatio, double spoolDiameterInches) {
            motorModel = MotorModel.CUSTOM;
            this.gearRatio = gearRatio;
            spoolDiameter = spoolDiameterInches;
            ticksPerUnit = ticksPerMotorTurn / (gearRatio * Math.PI * spoolDiameterInches);
            return this;
        }

        /** A slide on a spool with a motor from the list: {@code spool(MotorModel.GOBILDA_312_RPM, 1, 1.5)}. */
        public Config spool(MotorModel model, double gearRatio, double spoolDiameterInches) {
            motorModel = model;
            this.gearRatio = gearRatio;
            spoolDiameter = spoolDiameterInches;
            applyModel();
            return this;
        }

        /** An arm: degrees. {@code gearRatio} arm turns per motor turn. */
        public Config degrees(double ticksPerMotorTurn, double gearRatio) {
            motorModel = MotorModel.CUSTOM;
            this.gearRatio = gearRatio;
            spoolDiameter = 0;
            ticksPerUnit = ticksPerMotorTurn / (gearRatio * 360.0);
            return this;
        }

        /** An arm or pivot in degrees with a motor from the list: {@code degrees(MotorModel.REV_HD_HEX_60, 1)}. */
        public Config degrees(MotorModel model, double gearRatio) {
            motorModel = model;
            this.gearRatio = gearRatio;
            spoolDiameter = 0;
            applyModel();
            return this;
        }

        /** Works out ticksPerUnit from the motor model, gearRatio and spoolDiameter (nothing for CUSTOM). */
        public void applyModel() {
            if (motorModel == null || motorModel.isCustom() || !(gearRatio > 0)) {
                return;
            }
            double perOutputTurn = motorModel.ticksPerOutputTurn(gearRatio);
            ticksPerUnit = spoolDiameter > 0 ? perOutputTurn / (Math.PI * spoolDiameter) : perOutputTurn / 360.0;
        }

        /** "in" for a slide on a spool, "deg" for an arm (and "units" when it cannot tell). */
        public String unit() {
            if (spoolDiameter > 0) {
                return "in";
            }
            return motorModel == null || motorModel.isCustom() ? (gravity == Gravity.ARM ? "deg" : "units") : "deg";
        }

        @Override
        public Map<String, Object> partInfo() {
            Map<String, Object> info = new LinkedHashMap<>();
            MotorModel model = motorModel == null ? MotorModel.CUSTOM : motorModel;
            info.put("motor", model.isCustom() ? "custom" : model.label);
            String unit = unit();
            if (!model.isCustom()) {
                info.put("gearing after the motor", String.format(Locale.US, "%.2f : 1", 1 / gearRatio));
                double outputRpm = model.freeRpm * gearRatio;
                if (spoolDiameter > 0) {
                    info.put("spool", String.format(Locale.US, "%.2f in", spoolDiameter));
                    info.put("top speed", String.format(Locale.US, "%.1f in/s", outputRpm / 60 * Math.PI * spoolDiameter));
                    info.put("pull at stall", String.format(Locale.US, "%.1f lbf",
                            model.stallTorqueNm / gearRatio / (spoolDiameter / 2 * 0.0254) / 4.448));
                } else {
                    info.put("top speed", String.format(Locale.US, "%.0f deg/s", outputRpm * 6));
                    info.put("stall torque at the output", String.format(Locale.US, "%.2f N m", model.stallTorqueNm / gearRatio));
                }
            }
            info.put("ticks per " + unit, String.format(Locale.US, "%.3f", ticksPerUnit));
            info.put("limits", String.format(Locale.US, "%.2f to %.2f %s", Math.min(min, max), Math.max(min, max), unit));
            info.put("motors", motors.namesText());
            return info;
        }

        public Config limits(double lowest, double highest) {
            min = lowest;
            max = highest;
            return this;
        }

        public Config startPosition(double position) {
            startPosition = position;
            return this;
        }

        public Config pidf(double p, double i, double d, double f) {
            pidf.set(p, i, d, f);
            return this;
        }

        /** A vertical slide: kG is the power that holds it still. */
        public Config elevator(double holdPower) {
            gravity = Gravity.ELEVATOR;
            kG = holdPower;
            return this;
        }

        /** An arm: kG is the power that holds it level, levelAtDegrees where it is level. */
        public Config arm(double levelPower, double levelAtDegrees) {
            gravity = Gravity.ARM;
            kG = levelPower;
            levelAt = levelAtDegrees;
            return this;
        }

        /** Feedforward along the motion profile. */
        public Config feedforward(double velocityGain, double accelerationGain, double staticPower) {
            kV = velocityGain;
            kA = accelerationGain;
            kS = staticPower;
            return this;
        }

        /** Smooth moves: top speed (units/s) and acceleration (units/s^2). */
        public Config profile(double velocity, double acceleration) {
            maxVelocity = velocity;
            maxAcceleration = acceleration;
            return this;
        }

        public Config tolerance(double units) {
            tolerance = units;
            return this;
        }

        public Config maxPower(double up, double down) {
            maxPower = up;
            maxDownPower = down;
            return this;
        }
    }

    private final MotorGroup motors;
    private final Config config;
    private final Clock clock;
    private final PIDFController controller;
    private Mode mode = Mode.IDLE;
    private double target;
    private double reference;
    private double referenceVelocity;
    private double referenceAcceleration;
    private double openPower;
    private double power;
    private double lastTime = Double.NaN;
    private double homingStart;
    private double stalledSince = Double.NaN;
    private double pushingSince = Double.NaN;
    private boolean stalled;
    private double stalledTarget;
    private String message = "";

    /**
     * On the robot, keeping the encoder count (TeleOp after the auto: the hub keeps counting
     * between OpModes until the robot is switched off).
     */
    public PositionMechanism(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, Config config) {
        this(hardwareMap, config, false);
    }

    /**
     * On the robot. {@code resetEncoder} true in the autonomous INIT with the mechanism at
     * startPosition (usually all the way down): from then on the hub keeps counting.
     */
    public PositionMechanism(com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, Config config, boolean resetEncoder) {
        this(FtcMotors.group(hardwareMap, config.motors), config, Clock.SYSTEM);
        if (resetEncoder && motors.isAvailable()) {
            motors.resetEncoders();
            target = getPosition();
            reference = target;
        }
    }

    public PositionMechanism(MotorGroup motors, Config config, Clock clock) {
        this.motors = motors;
        this.config = config;
        this.clock = clock;
        config.applyModel();
        controller = new PIDFController(config.pidf);
        target = getPosition();
        reference = target;
    }

    public boolean isAvailable() {
        return motors.isAvailable();
    }

    // ---------------------------------------------------------------- commands

    /** Go to {@code position} (units), kept inside min and max. */
    public void setTarget(double position) {
        double clamped = MathUtil.clamp(position, Math.min(config.min, config.max), Math.max(config.min, config.max));
        if (stalled) {
            if (Math.abs(clamped - stalledTarget) <= config.tolerance) {
                return;   // the same command that stalled: stay off until a new one
            }
            stalled = false;
        }
        if (mode != Mode.HOLD) {
            startHolding();
        }
        target = clamped;
    }

    public void moveBy(double change) {
        setTarget(target + change);
    }

    /**
     * Holds where it is now. The motors stay off after building the mechanism until the first
     * command, so nothing moves during INIT; call this in start() to hold a raised slide at once.
     */
    public void hold() {
        stalled = false;
        startHolding();
    }

    /**
     * Stick control, -1 to 1: moves the target at manualSpeed; let go and it holds where it is.
     * Call every loop (with 0 when the stick is released).
     */
    public void manual(double stick) {
        double now = clock.seconds();
        double dt = Double.isNaN(lastTime) ? 0.02 : MathUtil.clamp(now - lastTime, 0, 0.1);
        if (Math.abs(stick) < 0.05) {
            return;
        }
        stalled = false;
        if (mode != Mode.HOLD) {
            startHolding();
        }
        // Never run the target far ahead of where the mechanism really is.
        double lead = Math.max(config.tolerance * 4, config.manualSpeed * 0.25);
        double next = target + stick * config.manualSpeed * dt;
        next = MathUtil.clamp(next, getPosition() - lead, getPosition() + lead);
        target = MathUtil.clamp(next, Math.min(config.min, config.max), Math.max(config.min, config.max));
        reference = target;
        referenceVelocity = 0;
    }

    /** Direct power (-1 to 1) until the next setTarget. Soft limits still apply. */
    public void setPower(double newPower) {
        stalled = false;
        mode = Mode.OPEN_LOOP;
        openPower = MathUtil.clamp(newPower, -1, 1);
    }

    /** Runs toward the bottom stop until it stops moving, then that is {@code min}. */
    public void home() {
        stalled = false;
        mode = Mode.HOMING;
        homingStart = clock.seconds();
        stalledSince = Double.NaN;
        message = "homing";
    }

    /** The mechanism is at {@code position} now (for example a limit switch at the bottom). */
    public void resetPosition(double position) {
        motors.setPosition((position - config.startPosition) * config.ticksPerUnit);
        controller.reset();
        if (mode == Mode.HOLD) {
            reference = position;
            referenceVelocity = 0;
        }
    }

    /** Motors off. */
    public void stop() {
        mode = Mode.IDLE;
        power = 0;
        motors.setPower(0);
    }

    private void startHolding() {
        mode = Mode.HOLD;
        reference = getPosition();
        referenceVelocity = 0;
        referenceAcceleration = 0;
        target = reference;
        controller.reset();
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
        double position = getPosition();
        double velocity = getVelocity();
        double output;
        switch (mode) {
            case HOLD:
                output = holdPower(position, velocity, dt);
                break;
            case OPEN_LOOP:
                output = openPower + gravityPower(position);
                // Soft limits: never push further out of range.
                if (position >= Math.max(config.min, config.max) && openPower > 0) {
                    output = gravityPower(position);
                } else if (position <= Math.min(config.min, config.max) && openPower < 0) {
                    output = 0;
                }
                break;
            case HOMING:
                output = homingPower(now, velocity);
                break;
            default:
                output = 0;
                break;
        }
        double up = MathUtil.clamp(config.maxPower, 0, 1);
        double down = config.gravity == Gravity.ELEVATOR ? MathUtil.clamp(config.maxDownPower, 0, 1) : up;
        power = MathUtil.clamp(output, -down, up);
        if (mode == Mode.HOLD && checkStall(now, position, velocity)) {
            power = 0;
        }
        motors.setPower(power);
    }

    /**
     * Pushing hard but not getting closer to the target (standing still, or even going the other
     * way) for stallSeconds: blocked, at a hard stop, or two motors turning against each other.
     * Motors off until a new command.
     */
    private boolean checkStall(double now, double position, double velocity) {
        double progress = velocity * Math.signum(target - position);
        boolean pushing = config.stallSeconds > 0 && Math.abs(power - gravityPower(position)) > 0.45
                && progress < Math.max(config.tolerance, 0.05) * 2
                && Math.abs(target - position) > config.tolerance * 2;
        if (!pushing) {
            pushingSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(pushingSince)) {
            pushingSince = now;
            return false;
        }
        if (now - pushingSince < config.stallSeconds) {
            return false;
        }
        stalled = true;
        stalledTarget = target;
        pushingSince = Double.NaN;
        message = String.format(Locale.US, "STALLED at %.2f (target %.2f): motors off. Blocked, a hard stop, or motors "
                + "turning against each other (run the direction check)", position, target);
        BaygoDashboard.log(message);
        mode = Mode.IDLE;
        controller.reset();
        return true;
    }

    private double holdPower(double position, double velocity, double dt) {
        stepProfile(dt);
        boolean atBottom = config.restAtBottom && target <= Math.min(config.min, config.max) + config.tolerance
                && position <= Math.min(config.min, config.max) + config.tolerance && reference == target;
        if (atBottom) {
            controller.reset();
            return 0;
        }
        double error = reference - position;
        double feedforward = gravityPower(position) + config.kV * referenceVelocity + config.kA * referenceAcceleration
                + config.kS * Math.signum(referenceVelocity);
        controller.setStaticRamp(Math.max(config.tolerance, 1e-6));
        return feedforward + controller.calculate(error, referenceVelocity - velocity, dt);
    }

    /** Trapezoid profile: the reference moves to the target at maxVelocity, speeding up and slowing down at maxAcceleration. */
    private void stepProfile(double dt) {
        double maxV = config.maxVelocity;
        double maxA = config.maxAcceleration;
        if (maxV <= 0 || maxA <= 0) {
            reference = target;
            referenceVelocity = 0;
            referenceAcceleration = 0;
            return;
        }
        double distance = target - reference;
        double stopSpeed = Math.sqrt(2 * maxA * Math.abs(distance));
        double wanted = Math.signum(distance) * Math.min(maxV, stopSpeed);
        double change = MathUtil.clamp(wanted - referenceVelocity, -maxA * dt, maxA * dt);
        double newVelocity = referenceVelocity + change;
        double step = (referenceVelocity + newVelocity) / 2 * dt;
        if (Math.abs(distance) < 1e-9 || (Math.signum(step) == Math.signum(distance) && Math.abs(step) >= Math.abs(distance))) {
            reference = target;
            referenceVelocity = 0;
            referenceAcceleration = 0;
            return;
        }
        reference += step;
        referenceAcceleration = change / dt;
        referenceVelocity = newVelocity;
    }

    private double homingPower(double now, double velocity) {
        double elapsed = now - homingStart;
        if (elapsed > config.homingTimeout) {
            message = "homing gave up after " + config.homingTimeout + " s: check the motor direction and homingPower";
            stop();
            return 0;
        }
        boolean stopped = Math.abs(velocity) < Math.max(config.tolerance, 0.05) * 2;
        if (elapsed > 0.2 && stopped) {
            if (Double.isNaN(stalledSince)) {
                stalledSince = now;
            } else if (now - stalledSince >= config.homingStallSeconds) {
                resetPosition(Math.min(config.min, config.max));
                message = "homed";
                startHolding();
                return 0;
            }
        } else {
            stalledSince = Double.NaN;
        }
        return -Math.abs(config.homingPower);
    }

    /** The gravity part of the power at {@code position} (kG, or kG x cos for an arm). */
    public double gravityPowerAt(double position) {
        return gravityPower(position);
    }

    private double gravityPower(double position) {
        switch (config.gravity) {
            case ELEVATOR:
                return config.kG;
            case ARM:
                return config.kG * Math.cos(Math.toRadians(position - config.levelAt));
            default:
                return 0;
        }
    }

    // ---------------------------------------------------------------- reading

    /** Where it is (units). */
    public double getPosition() {
        return config.startPosition + motors.getPosition() / safeTicks();
    }

    /** Speed (units/s). */
    public double getVelocity() {
        return motors.getVelocity() / safeTicks();
    }

    public double getTarget() {
        return target;
    }

    /** Where the motion profile is now (the target when there is no profile). */
    public double getReference() {
        return reference;
    }

    public double getPower() {
        return power;
    }

    public Mode getMode() {
        return mode;
    }

    /** At the target (and the profile has arrived). */
    public boolean isAtTarget() {
        return Math.abs(target - getPosition()) <= config.tolerance && reference == target;
    }

    public boolean isHoming() {
        return mode == Mode.HOMING;
    }

    /** True after the stall protection switched the motors off (until a new target). */
    public boolean isStalled() {
        return stalled;
    }

    /** "homed", or why homing stopped. */
    public String getMessage() {
        return message;
    }

    public MotorGroup getMotors() {
        return motors;
    }

    public Config getConfig() {
        return config;
    }

    /** "12.3 -> 20.0 (power 0.42)" for telemetry. */
    public String status() {
        if (!motors.isAvailable()) {
            return "MISSING " + motors.getMissing();
        }
        return String.format(Locale.US, "%.2f -> %.2f (power %.2f)%s", getPosition(), target, power,
                stalled ? " STALLED" : mode == Mode.HOMING ? " homing" : mode == Mode.IDLE ? " off" : "");
    }

    /** Position, target, profile and power on the dashboard graph, under {@code name}/... */
    public void show(String name) {
        if (!BaygoDashboard.isRunning() || !motors.isAvailable()) {
            return;
        }
        BaygoDashboard.put(name + "/position", getPosition());
        BaygoDashboard.put(name + "/target", target);
        BaygoDashboard.put(name + "/reference", reference);
        BaygoDashboard.put(name + "/power", power);
    }

    private double safeTicks() {
        return Math.abs(config.ticksPerUnit) < 1e-9 ? 1 : config.ticksPerUnit;
    }

    // ---------------------------------------------------------------- zero and limits (Calibratable)

    private boolean free;
    /** Ends marked by hand in this run (they move with the mechanism when the zero is set). */
    private boolean lowerMarked;
    private boolean upperMarked;

    @Override
    public String unit() {
        return config.unit();
    }

    @Override
    public double position() {
        return getPosition();
    }

    @Override
    public double lowerLimit() {
        return Math.min(config.min, config.max);
    }

    @Override
    public double upperLimit() {
        return Math.max(config.min, config.max);
    }

    /** true: motors off and coasting so it moves by hand (the encoder keeps counting). false: hold here. */
    @Override
    public void setFree(boolean makeFree) {
        free = makeFree;
        if (makeFree) {
            stop();
            motors.setBrake(false);
        } else {
            motors.setBrake(config.motors.brake);
            hold();
        }
    }

    @Override
    public boolean isFree() {
        return free;
    }

    /**
     * It is at startPosition now (all the way down for a slide): the encoders are reset here. Ends
     * marked by hand in this run stay at the same places, so the order of zero and ends does not matter.
     */
    @Override
    public void zeroHere() {
        double shift = config.startPosition - getPosition();
        motors.resetEncoders();
        if (lowerMarked) {
            config.min += shift;
        }
        if (upperMarked) {
            config.max += shift;
        }
        controller.reset();
        target = config.startPosition;   // known after the reset: no stale read right after it
        reference = target;
        referenceVelocity = 0;
    }

    /** This end of travel becomes the upper or lower limit (kept in order). */
    @Override
    public void setLimitHere(boolean upper) {
        double here = getPosition();
        if (upper) {
            config.max = here;
            upperMarked = true;
        } else {
            config.min = here;
            lowerMarked = true;
        }
        if (config.min > config.max) {
            double swap = config.min;
            config.min = config.max;
            config.max = swap;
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

    /** Moves the target with a stick, inside the limits. */
    @Override
    public void jog(double stick, double dt) {
        if (free && Math.abs(stick) >= 0.05) {
            setFree(false);
        }
        manual(stick);
    }

    @Override
    public String[] calibrationFields() {
        return new String[] {"min", "max"};
    }
}
