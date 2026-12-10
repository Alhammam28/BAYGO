package com.baymax.baygo.tuning;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * What a drivetrain can do, from a straight full-power run followed by a stop: top speed, how
 * fast it gets there, and how hard it brakes. Run it forward and sideways to get the strafe ratio.
 */
public final class DriveCharacterization {
    private final List<double[]> drive = new ArrayList<>();
    private final List<double[]> brake = new ArrayList<>();

    /** While driving at full power: time and distance travelled along the run (inches). */
    public void addDriving(double time, double distance) {
        drive.add(new double[] {time, distance});
    }

    /** After the power is cut: time and distance along the run. */
    public void addBraking(double time, double distance) {
        brake.add(new double[] {time, distance});
    }

    private static List<double[]> speeds(List<double[]> samples) {
        List<double[]> speeds = new ArrayList<>();
        for (int i = 1; i < samples.size(); i++) {
            double dt = samples.get(i)[0] - samples.get(i - 1)[0];
            if (dt > 1e-6) {
                speeds.add(new double[] {samples.get(i)[0], (samples.get(i)[1] - samples.get(i - 1)[1]) / dt});
            }
        }
        return speeds;
    }

    /** Top speed, inches per second: the median of the fastest fifth of the run. */
    public double topSpeed() {
        List<Double> values = new ArrayList<>();
        for (double[] speed : speeds(drive)) {
            values.add(speed[1]);
        }
        if (values.isEmpty()) {
            return Double.NaN;
        }
        Collections.sort(values);
        List<Double> top = values.subList((int) (values.size() * 0.8), values.size());
        return top.get(top.size() / 2);
    }

    /** Seconds to reach 63 % of top speed (first-order time constant). */
    public double timeConstant() {
        double top = topSpeed();
        if (drive.isEmpty() || Double.isNaN(top)) {
            return Double.NaN;
        }
        double start = drive.get(0)[0];
        for (double[] speed : speeds(drive)) {
            if (speed[1] >= 0.63 * top) {
                return speed[0] - start;
            }
        }
        return Double.NaN;
    }

    /** Braking deceleration, in/s^2: v^2 / (2 * stopping distance). */
    public double brakingDeceleration() {
        if (brake.size() < 2 || drive.size() < 2) {
            return Double.NaN;
        }
        List<double[]> driveSpeeds = speeds(drive);
        double v0 = driveSpeeds.get(driveSpeeds.size() - 1)[1];
        double stopping = brake.get(brake.size() - 1)[1] - brake.get(0)[1];
        if (stopping < 0.5) {
            return Double.NaN;
        }
        return v0 * v0 / (2 * stopping);
    }

    public String summary() {
        return String.format(Locale.US, "top speed %.1f in/s, time constant %.2f s, braking %.0f in/s2",
                topSpeed(), timeConstant(), brakingDeceleration());
    }
}
