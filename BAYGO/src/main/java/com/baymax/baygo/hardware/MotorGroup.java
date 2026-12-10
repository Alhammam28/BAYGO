package com.baymax.baygo.hardware;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Up to four motors that move one mechanism together (a slide with a motor on each side, two
 * intake rollers, a double flywheel). Each motor has its own direction, which can be flipped from
 * the dashboard while the robot runs; one encoder (or the average of all of them) measures the
 * mechanism. Motors missing from the robot configuration are skipped.
 * <pre>
 * new MotorGroup.Config()
 *         .motor("liftLeft")                  // FORWARD
 *         .motor("liftRight", true)           // reversed: it is mounted mirrored
 *         .encoder(1, false);                 // the encoder of motor 1 measures the lift
 * </pre>
 */
public final class MotorGroup {
    public static final int MAX_MOTORS = 4;

    /** One motor: its name and its direction. */
    public static class Slot {
        @Tune(live = false, help = "Name in the robot configuration (empty = not used). Applies at the next INIT")
        public String name = "";
        @Tune(help = "Turn this motor the other way (for example the mirrored motor of a pair)")
        public boolean reversed;

        public boolean isUsed() {
            return name != null && !name.trim().isEmpty();
        }
    }

    /** The motors of one mechanism, tunable from the dashboard. */
    public static class Config {
        public final Slot motor1 = new Slot();
        public final Slot motor2 = new Slot();
        public final Slot motor3 = new Slot();
        public final Slot motor4 = new Slot();
        @Tune(min = 0, max = 4, step = 1, help = "Which motor's encoder port measures the mechanism (1 to 4). 0 = average of all")
        public int encoderMotor = 1;
        @Tune(help = "The encoder counts the wrong way (for example an external encoder)")
        public boolean encoderReversed;
        @Tune(help = "Brake at zero power (false: coast, for flywheels)")
        public boolean brake = true;

        public Slot slot(int index) {
            switch (index) {
                case 0:
                    return motor1;
                case 1:
                    return motor2;
                case 2:
                    return motor3;
                case 3:
                    return motor4;
                default:
                    throw new IllegalArgumentException("motor " + (index + 1) + ": a group has motors 1 to " + MAX_MOTORS);
            }
        }

        /** Adds a motor turning FORWARD. */
        public Config motor(String name) {
            return motor(name, false);
        }

        /** Adds a motor; reversed = true for a motor that must turn the other way. */
        public Config motor(String name, boolean reversed) {
            for (int i = 0; i < MAX_MOTORS; i++) {
                Slot slot = slot(i);
                if (!slot.isUsed()) {
                    slot.name = name;
                    slot.reversed = reversed;
                    return this;
                }
            }
            throw new IllegalStateException("a mechanism has at most " + MAX_MOTORS + " motors");
        }

        /** Adds a motor with an FTC direction (REVERSE = turn the other way). */
        public Config motor(String name, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction direction) {
            return motor(name, direction == com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE);
        }

        /** Removes every motor (then add them again with motor(...)). */
        public Config clearMotors() {
            for (int i = 0; i < MAX_MOTORS; i++) {
                slot(i).name = "";
                slot(i).reversed = false;
            }
            return this;
        }

        /** Which motor's encoder measures the mechanism (1 to 4, 0 = average) and whether it counts backwards. */
        public Config encoder(int motorNumber, boolean reversed) {
            encoderMotor = motorNumber;
            encoderReversed = reversed;
            return this;
        }

        public Config brake(boolean brakeAtZero) {
            brake = brakeAtZero;
            return this;
        }

        /** "left, right": the motors in use, for display ("none set" when empty). */
        public String namesText() {
            StringBuilder text = new StringBuilder();
            for (String motorName : names()) {
                text.append(text.length() == 0 ? "" : ", ").append(motorName);
            }
            return text.length() == 0 ? "none set" : text.toString();
        }

        /** Names of the motors in use, in order. */
        public List<String> names() {
            List<String> names = new ArrayList<>();
            for (int i = 0; i < MAX_MOTORS; i++) {
                if (slot(i).isUsed()) {
                    names.add(slot(i).name.trim());
                }
            }
            return names;
        }

        /** Number of motors in use. */
        public int count() {
            return names().size();
        }
    }

    private static final double CACHE_THRESHOLD = 0.002;

    private final Config config;
    private final MotorIO[] motors = new MotorIO[MAX_MOTORS];
    private final boolean[] appliedReversed = new boolean[MAX_MOTORS];
    private final List<String> missing = new ArrayList<>();
    private Boolean appliedBrake;
    private int appliedEncoderMotor = -1;
    private boolean appliedEncoderReversed;
    private double offset;
    private double lastPosition;
    private double power;
    private final double[] lastPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    /**
     * @param config   the motors and their directions
     * @param hardware one entry per slot (motor1 first): the motor, or null when it is not in the
     *                 robot configuration or the slot is unused
     */
    public MotorGroup(Config config, MotorIO... hardware) {
        this.config = config;
        for (int i = 0; i < MAX_MOTORS; i++) {
            Slot slot = config.slot(i);
            motors[i] = i < hardware.length ? hardware[i] : null;
            if (slot.isUsed() && motors[i] == null) {
                missing.add(slot.name.trim());
            }
            if (motors[i] != null) {
                appliedReversed[i] = slot.reversed;
                motors[i].setReversed(slot.reversed);
            }
        }
        applyBrake();
        appliedEncoderMotor = config.encoderMotor;
        appliedEncoderReversed = config.encoderReversed;
        lastPosition = rawPosition();
    }

    /** False when none of the motors exist (the mechanism is not on this robot). */
    public boolean isAvailable() {
        for (MotorIO motor : motors) {
            if (motor != null) {
                return true;
            }
        }
        return false;
    }

    /** Motors that are in the config but not in the robot configuration. */
    public List<String> getMissing() {
        return Collections.unmodifiableList(missing);
    }

    /** Motors that exist. */
    public int size() {
        int count = 0;
        for (MotorIO motor : motors) {
            if (motor != null) {
                count++;
            }
        }
        return count;
    }

    /** The motor in slot {@code index} (0 = motor1), or null. */
    public MotorIO motor(int index) {
        return index >= 0 && index < MAX_MOTORS ? motors[index] : null;
    }

    public Config getConfig() {
        return config;
    }

    /** Same power for every motor (each in its own direction), -1 to 1. */
    public void setPower(double newPower) {
        applyConfig();
        power = Double.isNaN(newPower) ? 0 : MathUtil.clamp(newPower, -1, 1);
        for (int i = 0; i < MAX_MOTORS; i++) {
            write(i, power);
        }
    }

    /** Only motor {@code index} (0 = motor1) gets this power, the others 0. For direction checks. */
    public void setOnly(int index, double onlyPower) {
        applyConfig();
        power = 0;
        for (int i = 0; i < MAX_MOTORS; i++) {
            write(i, i == index ? MathUtil.clamp(onlyPower, -1, 1) : 0);
        }
    }

    private void write(int i, double value) {
        if (motors[i] == null) {
            return;
        }
        boolean changed = Double.isNaN(lastPowers[i]) || Math.abs(value - lastPowers[i]) > CACHE_THRESHOLD
                || (value == 0 && lastPowers[i] != 0);
        if (changed) {
            motors[i].setPower(value);
            lastPowers[i] = value;
        }
    }

    public double getPower() {
        return power;
    }

    /** Encoder ticks of the mechanism, positive in the mechanism's positive direction. */
    public double getPosition() {
        applyConfig();
        lastPosition = rawPosition() + offset;
        return lastPosition;
    }

    /** Encoder ticks per second. */
    public double getVelocity() {
        applyConfig();
        return encoderSign() * sumOrSingle(false);
    }

    /** Total current of all the motors, amps. Slow on a real robot: read it a few times a second. */
    public double getCurrent() {
        double total = 0;
        boolean any = false;
        for (MotorIO motor : motors) {
            if (motor != null) {
                double current = motor.getCurrent();
                if (!Double.isNaN(current)) {
                    total += current;
                    any = true;
                }
            }
        }
        return any ? total : Double.NaN;
    }

    /** Makes the current position read {@code ticks}. */
    public void setPosition(double ticks) {
        offset = ticks - rawPosition();
        lastPosition = ticks;
    }

    /** Resets the encoders: the position reads 0. */
    public void resetEncoders() {
        for (MotorIO motor : motors) {
            if (motor != null) {
                motor.resetEncoder();
            }
        }
        setPosition(0);
    }

    /** Brake or coast at zero power, for now (the config value comes back at the next change). */
    public void setBrake(boolean brake) {
        for (MotorIO motor : motors) {
            if (motor != null) {
                motor.setBrake(brake);
            }
        }
        appliedBrake = brake;
    }

    /**
     * Applies dashboard changes: a flipped motor turns the other way at once; when the measuring
     * encoder changes (flipped motor, another encoder), the position stays where it was.
     */
    private void applyConfig() {
        boolean encoderChanged = config.encoderMotor != appliedEncoderMotor || config.encoderReversed != appliedEncoderReversed;
        for (int i = 0; i < MAX_MOTORS; i++) {
            boolean wanted = config.slot(i).reversed;
            if (motors[i] != null && wanted != appliedReversed[i]) {
                motors[i].setReversed(wanted);
                appliedReversed[i] = wanted;
                lastPowers[i] = Double.NaN;
                if (usesEncoderOf(i)) {
                    encoderChanged = true;
                }
            }
        }
        if (encoderChanged) {
            appliedEncoderMotor = config.encoderMotor;
            appliedEncoderReversed = config.encoderReversed;
            offset = lastPosition - rawPosition();
        }
        if (appliedBrake == null || appliedBrake != config.brake) {
            applyBrake();
        }
    }

    private void applyBrake() {
        for (MotorIO motor : motors) {
            if (motor != null) {
                motor.setBrake(config.brake);
            }
        }
        appliedBrake = config.brake;
    }

    private boolean usesEncoderOf(int index) {
        return config.encoderMotor == 0 || config.encoderMotor - 1 == index;
    }

    private double encoderSign() {
        return config.encoderReversed ? -1 : 1;
    }

    private double rawPosition() {
        return encoderSign() * sumOrSingle(true);
    }

    /** The encoder motor's reading, or the average of every motor when encoderMotor is 0. */
    private double sumOrSingle(boolean position) {
        int chosen = config.encoderMotor - 1;
        if (chosen >= 0 && chosen < MAX_MOTORS && motors[chosen] != null) {
            return position ? motors[chosen].getPosition() : motors[chosen].getVelocity();
        }
        double sum = 0;
        int count = 0;
        for (MotorIO motor : motors) {
            if (motor != null) {
                sum += position ? motor.getPosition() : motor.getVelocity();
                count++;
            }
        }
        return count == 0 ? 0 : sum / count;
    }
}
