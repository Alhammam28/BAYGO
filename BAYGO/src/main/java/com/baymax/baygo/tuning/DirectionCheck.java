package com.baymax.baygo.tuning;

import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.MotorIO;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Finds the motors of a mechanism that turn the wrong way: each motor gets a short push on its
 * own (the others coast) and the mechanism's encoder shows which way it went. A motor that moves
 * it backwards is reversed in the config; {@link #fix()} flips it. Works for slides, intakes and
 * shooters with any number of motors. Call {@link #update} every loop until it returns true.
 */
public final class DirectionCheck {
    public enum Result {
        /** Not tested yet. */
        WAITING,
        /** Turns the same way as the encoder counts. */
        OK,
        /** Turns the other way: flip it. */
        REVERSED,
        /** Did not move (too heavy, blocked, or no encoder to see it). */
        NO_MOVEMENT,
        /** Not in the robot configuration. */
        MISSING
    }

    /** Push power (it tries the other way too when nothing moves). */
    public double power = 0.3;
    public double pulseSeconds = 0.3;
    public double restSeconds = 0.3;
    /** Encoder ticks that count as "it moved". */
    public double minTicks = 15;

    private final MotorGroup group;
    private final Result[] results = new Result[MotorGroup.MAX_MOTORS];
    private final double[] moved = new double[MotorGroup.MAX_MOTORS];
    private int index = -1;
    private int attempt;
    private boolean pulsing;
    private boolean done;
    private double phaseStart;
    private double startPosition;

    public DirectionCheck(MotorGroup group) {
        this.group = group;
        for (int i = 0; i < results.length; i++) {
            boolean used = group.getConfig().slot(i).isUsed();
            results[i] = !used ? null : group.motor(i) == null ? Result.MISSING : Result.WAITING;
        }
    }

    /** Starts with the first motor. */
    public void start(double now) {
        group.setBrake(false);
        index = next(-1);
        attempt = 0;
        done = index < 0;
        startPulse(now);
    }

    /** One step; true when every motor was tested (the motors are off then). */
    public boolean update(double now) {
        if (done || index < 0) {
            return true;
        }
        if (pulsing) {
            double sign = attempt == 0 ? 1 : -1;
            group.setOnly(index, sign * power);
            if (now - phaseStart >= pulseSeconds) {
                double delta = referencePosition() - startPosition;
                group.setOnly(index, 0);
                pulsing = false;
                phaseStart = now;
                if (Math.abs(delta) >= minTicks) {
                    moved[index] = delta * sign;
                    results[index] = delta * sign > 0 ? Result.OK : Result.REVERSED;
                    attempt = 2;
                } else if (attempt == 0) {
                    attempt = 1;
                } else {
                    results[index] = Result.NO_MOVEMENT;
                    attempt = 2;
                }
            }
            return false;
        }
        group.setPower(0);
        if (now - phaseStart < restSeconds) {
            return false;
        }
        if (attempt >= 2) {
            index = next(index);
            attempt = 0;
            if (index < 0) {
                done = true;
                group.setPower(0);
                group.setBrake(group.getConfig().brake);
                return true;
            }
        }
        startPulse(now);
        return false;
    }

    /** Stops the test (motors off). */
    public void cancel() {
        done = true;
        group.setPower(0);
        group.setBrake(group.getConfig().brake);
    }

    private void startPulse(double now) {
        if (index < 0) {
            return;
        }
        pulsing = true;
        phaseStart = now;
        startPosition = referencePosition();
    }

    private int next(int from) {
        for (int i = from + 1; i < MotorGroup.MAX_MOTORS; i++) {
            if (group.motor(i) != null) {
                return i;
            }
        }
        return -1;
    }

    /**
     * The encoder the mechanism is measured with; when the group averages every encoder, the first
     * motor's (an average hides a reversed motor).
     */
    private double referencePosition() {
        MotorGroup.Config config = group.getConfig();
        int chosen = config.encoderMotor - 1;
        MotorIO reference = chosen >= 0 && chosen < MotorGroup.MAX_MOTORS ? group.motor(chosen) : null;
        if (reference == null) {
            reference = group.motor(next(-1));
        }
        double sign = config.encoderReversed ? -1 : 1;
        return reference == null ? 0 : sign * reference.getPosition();
    }

    public boolean isDone() {
        return done;
    }

    /** Result for motor slot {@code index} (0 = motor1), null for an unused slot. */
    public Result result(int index) {
        return results[index];
    }

    /** Motors found reversed (slot numbers 1 to 4). */
    public List<Integer> reversedMotors() {
        List<Integer> reversed = new ArrayList<>();
        for (int i = 0; i < results.length; i++) {
            if (results[i] == Result.REVERSED) {
                reversed.add(i + 1);
            }
        }
        return reversed;
    }

    /**
     * Flips what was found wrong in the config (live): each reversed motor, or the encoder when the
     * measuring motor itself counted backwards. Returns what it changed.
     */
    public List<String> fix() {
        MotorGroup.Config config = group.getConfig();
        List<String> changes = new ArrayList<>();
        int reference = config.encoderMotor - 1;
        if (reference >= 0 && reference < results.length && results[reference] == Result.REVERSED) {
            // The measuring motor's own encoder counts against its power: the encoder is the odd one.
            config.encoderReversed = !config.encoderReversed;
            changes.add("encoderReversed = " + config.encoderReversed);
            for (int i = 0; i < results.length; i++) {
                if (results[i] == Result.OK) {
                    results[i] = Result.REVERSED;
                } else if (results[i] == Result.REVERSED) {
                    results[i] = Result.OK;
                }
            }
        }
        for (int i = 0; i < results.length; i++) {
            if (results[i] == Result.REVERSED) {
                MotorGroup.Slot slot = config.slot(i);
                slot.reversed = !slot.reversed;
                results[i] = Result.OK;
                changes.add("motor" + (i + 1) + " (" + slot.name + ") reversed = " + slot.reversed);
            }
        }
        return changes;
    }

    /** One line per motor for telemetry. */
    public List<String> lines() {
        List<String> lines = new ArrayList<>();
        for (int i = 0; i < results.length; i++) {
            if (results[i] == null) {
                continue;
            }
            MotorGroup.Slot slot = group.getConfig().slot(i);
            String detail;
            switch (results[i]) {
                case OK:
                    detail = String.format(Locale.US, "OK (%+.0f ticks)", moved[i]);
                    break;
                case REVERSED:
                    detail = String.format(Locale.US, "REVERSED (%+.0f ticks): flip it", moved[i]);
                    break;
                case NO_MOVEMENT:
                    detail = "did not move: more power, or check its encoder";
                    break;
                case MISSING:
                    detail = "MISSING from the robot configuration";
                    break;
                default:
                    detail = i == index && !done ? "testing..." : "waiting";
                    break;
            }
            lines.add("motor" + (i + 1) + " " + slot.name + (slot.reversed ? " (reversed)" : "") + ": " + detail);
        }
        return lines;
    }
}
