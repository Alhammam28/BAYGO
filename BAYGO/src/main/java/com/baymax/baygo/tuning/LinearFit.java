package com.baymax.baygo.tuning;

import java.util.List;

/** Least-squares straight line y = intercept + slope * x, with how well it fits (R squared). */
public final class LinearFit {
    public final double slope;
    public final double intercept;
    public final double rSquared;
    public final int count;

    private LinearFit(double slope, double intercept, double rSquared, int count) {
        this.slope = slope;
        this.intercept = intercept;
        this.rSquared = rSquared;
        this.count = count;
    }

    public static LinearFit of(double[] xs, double[] ys) {
        if (xs.length != ys.length || xs.length < 2) {
            throw new IllegalArgumentException("need at least two points");
        }
        int n = xs.length;
        double meanX = 0;
        double meanY = 0;
        for (int i = 0; i < n; i++) {
            meanX += xs[i];
            meanY += ys[i];
        }
        meanX /= n;
        meanY /= n;
        double sxx = 0;
        double sxy = 0;
        double syy = 0;
        for (int i = 0; i < n; i++) {
            double dx = xs[i] - meanX;
            double dy = ys[i] - meanY;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }
        if (sxx < 1e-12) {
            throw new IllegalArgumentException("all x values are the same");
        }
        double slope = sxy / sxx;
        double intercept = meanY - slope * meanX;
        double rSquared = syy < 1e-12 ? 1 : (sxy * sxy) / (sxx * syy);
        return new LinearFit(slope, intercept, rSquared, n);
    }

    public static LinearFit of(List<double[]> points) {
        double[] xs = new double[points.size()];
        double[] ys = new double[points.size()];
        for (int i = 0; i < points.size(); i++) {
            xs[i] = points.get(i)[0];
            ys[i] = points.get(i)[1];
        }
        return of(xs, ys);
    }

    public double at(double x) {
        return intercept + slope * x;
    }
}
