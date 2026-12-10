package com.baymax.baygo.mechanisms;

import com.baymax.baygo.dashboard.Tune;

/**
 * Unjams a roller (intake, kicker): when the motor pulls a lot of current for a while it is stuck,
 * so it runs backwards for a moment, then forwards again. Give it the power you want and the
 * measured current; use the power it returns.
 */
public class StallGuard {
    @Tune(min = 1, max = 15, step = 0.25, help = "Current that means stuck, amps")
    public double stallCurrent = 6;
    @Tune(min = 0.05, max = 2, step = 0.05, help = "Stuck this long before unjamming, s")
    public double stallSeconds = 0.25;
    @Tune(min = 0.05, max = 2, step = 0.05, help = "Run backwards this long, s")
    public double reverseSeconds = 0.3;
    @Tune(min = 0, max = 1, step = 0.05, help = "Backwards power")
    public double reversePower = 0.6;
    @Tune(min = 0, max = 5, step = 0.1, help = "No new unjam for this long, s")
    public double cooldownSeconds = 0.8;
    public boolean enabled = true;

    private double highSince = Double.NaN;
    private double reverseUntil = Double.NEGATIVE_INFINITY;
    private double quietUntil = Double.NEGATIVE_INFINITY;
    private int jams;

    /** The power to send this loop. */
    public double filter(double time, double requestedPower, double current) {
        if (!enabled) {
            return requestedPower;
        }
        if (time < reverseUntil) {
            return -Math.signum(requestedPower == 0 ? 1 : requestedPower) * reversePower;
        }
        if (Math.abs(requestedPower) < 0.05 || current < stallCurrent || time < quietUntil) {
            highSince = Double.NaN;
            return requestedPower;
        }
        if (Double.isNaN(highSince)) {
            highSince = time;
        } else if (time - highSince >= stallSeconds) {
            jams++;
            highSince = Double.NaN;
            reverseUntil = time + reverseSeconds;
            quietUntil = reverseUntil + cooldownSeconds;
            return -Math.signum(requestedPower) * reversePower;
        }
        return requestedPower;
    }

    public boolean isUnjamming(double time) {
        return time < reverseUntil;
    }

    public int getJams() {
        return jams;
    }

    /** Forgets jams and timers (call when an OpMode starts). */
    public void reset() {
        highSince = Double.NaN;
        reverseUntil = Double.NEGATIVE_INFINITY;
        quietUntil = Double.NEGATIVE_INFINITY;
        jams = 0;
    }
}
