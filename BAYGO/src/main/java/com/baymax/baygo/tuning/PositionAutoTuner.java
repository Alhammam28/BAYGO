package com.baymax.baygo.tuning;

import com.baymax.baygo.mechanisms.PositionMechanism;

import java.util.Locale;

/**
 * Auto-tune for a slide, an arm or a turret (relay method): with kG holding it up, the power
 * flips between +relayPower and -relayPower around where it stands, and the swing it settles into
 * gives P and D (kP = 0.4 Ku, kD = kP Tu / 4). Set kG first (GravityFinder). It moves only a
 * little and stops if it swings further than maxSwing.
 */
public final class PositionAutoTuner {
    public enum Phase {
        RUNNING, DONE, FAILED
    }

    public double relayPower = 0.2;
    /** Stop if it swings further than this from the start (units). */
    public double maxSwing = 6;
    public double timeout = 12;
    public int cycles = 4;

    private final PositionMechanism mechanism;
    private RelayTuner relay;
    private Phase phase = Phase.RUNNING;
    private double startTime;
    private double center;
    private String message = "";

    public PositionAutoTuner(PositionMechanism mechanism) {
        this.mechanism = mechanism;
    }

    public void start(double now) {
        center = mechanism.getPosition();
        double hysteresis = Math.max(mechanism.getConfig().tolerance * 0.1, 0.02);
        relay = new RelayTuner(center, relayPower, hysteresis, cycles);
        startTime = now;
        phase = Phase.RUNNING;
        message = "swinging around " + String.format(Locale.US, "%.2f", center);
    }

    /** One step; true when finished (the motors are off then). */
    public boolean update(double now) {
        if (phase != Phase.RUNNING) {
            return true;
        }
        double position = mechanism.getPosition();
        if (Math.abs(position - center) > maxSwing) {
            return finish(Phase.FAILED, String.format(Locale.US, "swung %.1f units: lower relayPower", position - center));
        }
        if (now - startTime > timeout) {
            return finish(Phase.FAILED, "no steady swing: raise relayPower (or set kG first)");
        }
        double output = relay.update(now - startTime, position);
        if (relay.isDone()) {
            double[] pid = relay.pid();
            boolean valid = pid[0] > 0 && !Double.isNaN(pid[2]);
            return finish(valid ? Phase.DONE : Phase.FAILED, valid ? relay.summary() : "could not measure: " + relay.summary());
        }
        mechanism.getMotors().setPower(mechanism.gravityPowerAt(position) + output);
        return false;
    }

    private boolean finish(Phase result, String text) {
        phase = result;
        message = text;
        mechanism.stop();
        return true;
    }

    public void cancel() {
        if (phase == Phase.RUNNING) {
            finish(Phase.FAILED, "stopped");
        }
    }

    public Phase getPhase() {
        return phase;
    }

    public String getMessage() {
        return message;
    }

    /** {kP, kI, kD} for the mechanism's pidf. */
    public double[] gains() {
        return relay == null ? new double[] {Double.NaN, Double.NaN, Double.NaN} : relay.pid();
    }
}
