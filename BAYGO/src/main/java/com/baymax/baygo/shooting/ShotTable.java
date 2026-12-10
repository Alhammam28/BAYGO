package com.baymax.baygo.shooting;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Calibration table: distance (inches) to a value such as flywheel RPM. Between two calibration
 * points the value is interpolated in a straight line; outside them the nearest end is used.
 */
public class ShotTable {
    private final List<double[]> points = new ArrayList<>();

    /** Adds or replaces the value at {@code distance}. */
    public ShotTable add(double distance, double value) {
        for (int i = 0; i < points.size(); i++) {
            if (points.get(i)[0] == distance) {
                points.set(i, new double[] {distance, value});
                return this;
            }
        }
        int index = 0;
        while (index < points.size() && points.get(index)[0] < distance) {
            index++;
        }
        points.add(index, new double[] {distance, value});
        return this;
    }

    public boolean isEmpty() {
        return points.isEmpty();
    }

    public int size() {
        return points.size();
    }

    public void clear() {
        points.clear();
    }

    /** Distance of calibration point {@code index} (sorted from near to far). */
    public double distanceAt(int index) {
        return points.get(index)[0];
    }

    public double valueAt(int index) {
        return points.get(index)[1];
    }

    /** Changes the value of a calibration point (the dashboard edits the table this way). */
    public void setValueAt(int index, double value) {
        points.get(index)[1] = value;
    }

    /** Interpolated value at {@code distance}, or NaN when the table is empty. */
    public double get(double distance) {
        if (points.isEmpty()) {
            return Double.NaN;
        }
        double[] first = points.get(0);
        double[] last = points.get(points.size() - 1);
        if (distance <= first[0]) {
            return first[1];
        }
        if (distance >= last[0]) {
            return last[1];
        }
        for (int i = 1; i < points.size(); i++) {
            double[] upper = points.get(i);
            if (distance <= upper[0]) {
                double[] lower = points.get(i - 1);
                double fraction = (distance - lower[0]) / (upper[0] - lower[0]);
                return lower[1] + (upper[1] - lower[1]) * fraction;
            }
        }
        return last[1];
    }

    /** The table as Java code, ready to paste into a config file. */
    public String toJavaCode() {
        StringBuilder builder = new StringBuilder();
        for (double[] point : points) {
            builder.append(String.format(Locale.US, ".speed(%.1f, %.0f)", point[0], point[1]));
        }
        return builder.toString();
    }
}
