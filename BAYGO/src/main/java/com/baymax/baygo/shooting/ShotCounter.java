package com.baymax.baygo.shooting;

import com.baymax.baygo.dashboard.Tune;

/**
 * Counts balls shot without a sensor: every ball pulls the flywheel speed down for a moment. Also
 * keeps an estimate of how many are still loaded.
 */
public class ShotCounter {
    @Tune(min = 50, max = 1500, step = 10, help = "Speed drop that means a ball went through, rpm")
    public double dropRpm = 250;
    @Tune(min = 10, max = 1000, step = 10, help = "Back within this of the target: ready to count again, rpm")
    public double recoverRpm = 100;
    @Tune(min = 1, max = 10, step = 1, help = "Balls the robot can hold")
    public int capacity = 4;

    private boolean armed = true;
    private int shots;
    private int loaded;

    /** Call every loop. Returns true on the loop a shot is counted. */
    public boolean update(double targetRpm, double rpm, boolean feeding) {
        if (targetRpm < 500) {
            armed = true;
            return false;
        }
        double drop = targetRpm - rpm;
        if (armed && feeding && drop > dropRpm) {
            armed = false;
            shots++;
            loaded = Math.max(0, loaded - 1);
            return true;
        }
        if (!armed && drop < recoverRpm) {
            armed = true;
        }
        return false;
    }

    public void setLoaded(int balls) {
        loaded = Math.max(0, Math.min(capacity, balls));
    }

    public void addLoaded(int balls) {
        setLoaded(loaded + balls);
    }

    public int getLoaded() {
        return loaded;
    }

    public int getShots() {
        return shots;
    }

    public boolean isEmpty() {
        return loaded == 0;
    }

    /** Zero shots, nothing loaded (call when an OpMode starts). */
    public void reset() {
        armed = true;
        shots = 0;
        loaded = 0;
    }
}
