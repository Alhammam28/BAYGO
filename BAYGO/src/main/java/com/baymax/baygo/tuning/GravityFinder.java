package com.baymax.baygo.tuning;

import com.baymax.baygo.mechanisms.PositionMechanism;

import java.util.Locale;

/**
 * Measures kG and kS of a slide or an arm: the power is raised slowly until it starts going up,
 * then lowered until it starts going down. Holding power kG is the middle of the two, friction
 * kS half the gap. It moves only a little. Call {@link #update} every loop until it returns true.
 */
public final class GravityFinder {
    public enum Phase {
        UP, DOWN, DONE, FAILED
    }

    /** How fast the power changes (per second). */
    public double rampRate = 0.08;
    /** Speed (units/s) that counts as moving. */
    public double moveSpeed = 0.5;
    /** Never more power than this. */
    public double maxPower = 0.7;
    /** Stop when it moved further than this from the start (units). */
    public double maxTravel = 6;

    private final PositionMechanism mechanism;
    private Phase phase = Phase.UP;
    private double startTime;
    private double startPosition;
    private double phaseStart;
    private double phaseStartPower;
    private double power;
    private double upPower = Double.NaN;
    private double downPower = Double.NaN;
    private double measuredAt;
    private String message = "";

    public GravityFinder(PositionMechanism mechanism) {
        this.mechanism = mechanism;
    }

    public void start(double now) {
        phase = Phase.UP;
        startTime = now;
        phaseStart = now;
        phaseStartPower = 0;
        startPosition = mechanism.getPosition();
        power = 0;
        message = "raising the power until it goes up";
    }

    /** One step; true when finished (motors hold their last power: call stop or setTarget next). */
    public boolean update(double now) {
        if (phase == Phase.DONE || phase == Phase.FAILED) {
            return true;
        }
        double position = mechanism.getPosition();
        double velocity = mechanism.getVelocity();
        if (Math.abs(position - startPosition) > maxTravel) {
            return fail(String.format(Locale.US, "moved %.1f units: lower rampRate", position - startPosition));
        }
        if (phase == Phase.UP) {
            power = phaseStartPower + rampRate * (now - phaseStart);
            if (velocity > moveSpeed) {
                upPower = power;
                phase = Phase.DOWN;
                phaseStart = now;
                phaseStartPower = power;
                message = "lowering the power until it goes down";
            } else if (power > maxPower) {
                return fail("did not go up by maxPower: check the motor directions");
            }
        } else {
            power = phaseStartPower - rampRate * (now - phaseStart);
            if (velocity < -moveSpeed) {
                downPower = power;
                measuredAt = position;
                phase = Phase.DONE;
                mechanism.setPower(0);
                message = summary();
                return true;
            } else if (power < -maxPower) {
                return fail("did not come down: is something holding it?");
            }
        }
        mechanism.getMotors().setPower(power);
        return false;
    }

    private boolean fail(String reason) {
        phase = Phase.FAILED;
        message = reason;
        mechanism.stop();
        return true;
    }

    public Phase getPhase() {
        return phase;
    }

    public String getMessage() {
        return message;
    }

    /** Power that holds it still where it was measured. */
    public double holdPower() {
        return (upPower + downPower) / 2;
    }

    /** kG for the config: the hold power, or for an arm the hold power when level. */
    public double kG() {
        PositionMechanism.Config config = mechanism.getConfig();
        if (config.gravity == PositionMechanism.Gravity.ARM) {
            double cosine = Math.cos(Math.toRadians(measuredAt - config.levelAt));
            return Math.abs(cosine) < 0.3 ? Double.NaN : holdPower() / cosine;
        }
        return holdPower();
    }

    /** Power that overcomes friction. */
    public double kS() {
        return Math.max(0, (upPower - downPower) / 2);
    }

    public String summary() {
        return String.format(Locale.US, "up at %.3f, down at %.3f -> kG %.3f, kS %.3f", upPower, downPower, kG(), kS());
    }
}
