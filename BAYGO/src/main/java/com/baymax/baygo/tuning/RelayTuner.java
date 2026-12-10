package com.baymax.baygo.tuning;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Relay auto-tuning (Astrom-Hagglund). The mechanism is pushed back and forth with a fixed power
 * around the target; the oscillation it settles into gives the ultimate gain Ku and period Tu,
 * and from those gains that do not overshoot much.
 */
public final class RelayTuner {
    private final double target;
    private final double power;
    private final double hysteresis;
    private final int cycles;

    private double output;
    private final List<Double> risingTimes = new ArrayList<>();
    private final List<Double> peaks = new ArrayList<>();
    private final List<Double> valleys = new ArrayList<>();
    private double cycleMax = Double.NEGATIVE_INFINITY;
    private double cycleMin = Double.POSITIVE_INFINITY;
    private boolean started;

    /**
     * @param target     where to oscillate around (for example 0 rad)
     * @param power      relay output size, for example 0.3
     * @param hysteresis switching band, a little above the sensor noise
     * @param cycles     full oscillations to measure (the first one is skipped)
     */
    public RelayTuner(double target, double power, double hysteresis, int cycles) {
        this.target = target;
        this.power = Math.abs(power);
        this.hysteresis = Math.abs(hysteresis);
        this.cycles = Math.max(2, cycles);
        this.output = this.power;
    }

    /** Feed the measurement; returns the power to send. */
    public double update(double time, double measurement) {
        double error = target - measurement;
        cycleMax = Math.max(cycleMax, measurement);
        cycleMin = Math.min(cycleMin, measurement);
        if (output < 0 && error > hysteresis) {
            output = power;
            risingTimes.add(time);
            if (started) {
                peaks.add(cycleMax);
                valleys.add(cycleMin);
            }
            started = true;
            cycleMax = Double.NEGATIVE_INFINITY;
            cycleMin = Double.POSITIVE_INFINITY;
        } else if (output > 0 && error < -hysteresis) {
            output = -power;
        }
        return isDone() ? 0 : output;
    }

    public boolean isDone() {
        return risingTimes.size() > cycles + 1;
    }

    /** Oscillation period, seconds (averaged over the measured cycles). */
    public double ultimatePeriod() {
        if (risingTimes.size() < 3) {
            return Double.NaN;
        }
        List<Double> times = risingTimes.subList(1, risingTimes.size());
        return (times.get(times.size() - 1) - times.get(0)) / (times.size() - 1);
    }

    /** Ultimate gain Ku = 4 d / (pi a), d the relay power and a the oscillation amplitude. */
    public double ultimateGain() {
        if (peaks.isEmpty()) {
            return Double.NaN;
        }
        double amplitude = 0;
        for (int i = 0; i < peaks.size(); i++) {
            amplitude += (peaks.get(i) - valleys.get(i)) / 2;
        }
        amplitude /= peaks.size();
        return 4 * power / (Math.PI * Math.max(amplitude, 1e-9));
    }

    /**
     * {kP, kI, kD} for a position loop such as a turret (the mechanism already integrates, so no
     * I): kP = 0.4 Ku and kD = kP Tu / 4. In simulation this settles with a few percent overshoot.
     */
    public double[] pid() {
        double ku = ultimateGain();
        double tu = ultimatePeriod();
        double kp = 0.4 * ku;
        return new double[] {kp, 0, kp * tu / 4};
    }

    public String summary() {
        double[] pid = pid();
        return String.format(Locale.US, "Ku %.3f, Tu %.3f s -> kP %.3f, kI %.3f, kD %.4f",
                ultimateGain(), ultimatePeriod(), pid[0], pid[1], pid[2]);
    }
}
