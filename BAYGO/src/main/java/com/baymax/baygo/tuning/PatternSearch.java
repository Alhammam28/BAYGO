package com.baymax.baygo.tuning;

/**
 * Pattern search over positive values with steps that multiply: each value is tried a bit up and a
 * bit down, the better one is kept, the step grows after a win and shrinks after a miss both ways.
 * It stops when every step is small. Made for slow, slightly noisy measurements such as one test
 * on the real robot per try: it re-measures the best values now and then so one lucky try cannot
 * stop the search early.
 * <pre>
 * PatternSearch search = new PatternSearch(start, min, max, 1.6, 1.08, 0.03);
 * double[] values;
 * while ((values = search.next()) != null) {
 *     search.report(cost(values));   // lower is better
 * }
 * double[] best = search.best();
 * </pre>
 */
final class PatternSearch {
    private enum Mode {
        FIRST, TRY, RECHECK
    }

    private static final double GROW = 1.25;
    private static final int MISSES_BEFORE_RECHECK = 4;

    private final double[] min;
    private final double[] max;
    private final double[] best;
    private final double[] step;
    private final double minStep;
    private final double maxStep;
    private final double minImprovement;

    private double bestCost = Double.NaN;
    private double startCost = Double.NaN;
    private double[] candidate;
    private Mode mode = Mode.FIRST;
    private int coordinate;
    private int direction = 1;
    private boolean triedOther;
    private boolean recheckPending;
    private int missesSinceWin;
    private int evaluations;
    private int wins;

    /**
     * @param start          first values (also measured first)
     * @param min            lowest allowed value of each, above 0
     * @param max            highest allowed value of each
     * @param firstStep      first step factor, for example 1.6 (60 % up or down)
     * @param minStep        stop when every step factor is below this, for example 1.08
     * @param minImprovement a try must beat the best by this fraction to count, for example 0.03
     */
    PatternSearch(double[] start, double[] min, double[] max, double firstStep, double minStep, double minImprovement) {
        int n = start.length;
        this.min = min.clone();
        this.max = max.clone();
        this.best = new double[n];
        this.step = new double[n];
        for (int i = 0; i < n; i++) {
            best[i] = clamp(start[i], min[i], max[i]);
            step[i] = Math.max(firstStep, minStep * 1.01);
        }
        this.minStep = minStep;
        this.maxStep = Math.max(firstStep, 2.0);
        this.minImprovement = Math.max(0, minImprovement);
    }

    /** The values to measure next, or null when the search is finished. */
    double[] next() {
        if (Double.isNaN(bestCost)) {
            mode = Mode.FIRST;
            candidate = best.clone();
            return candidate.clone();
        }
        if (recheckPending) {
            mode = Mode.RECHECK;
            candidate = best.clone();
            return candidate.clone();
        }
        for (int guard = 0; guard < 4 * best.length + 4; guard++) {
            if (isDone()) {
                return null;
            }
            if (step[coordinate] < minStep) {
                nextCoordinate();
                continue;
            }
            double value = clamp(best[coordinate] * Math.pow(step[coordinate], direction), min[coordinate], max[coordinate]);
            if (Math.abs(value - best[coordinate]) <= 1e-9 * Math.max(1e-9, Math.abs(best[coordinate]))) {
                // Against a limit: that way counts as tried.
                miss();
                continue;
            }
            mode = Mode.TRY;
            candidate = best.clone();
            candidate[coordinate] = value;
            return candidate.clone();
        }
        return null;
    }

    /** The cost of the values from the last {@link #next()} (lower is better; NaN counts as very bad). */
    void report(double cost) {
        if (candidate == null) {
            return;
        }
        double value = Double.isNaN(cost) || Double.isInfinite(cost) ? Double.MAX_VALUE / 4 : cost;
        evaluations++;
        switch (mode) {
            case FIRST:
                bestCost = value;
                startCost = value;
                break;
            case RECHECK:
                // The best values measured again: average the two so a lucky first measurement fades.
                bestCost = 0.5 * (bestCost + value);
                recheckPending = false;
                break;
            default:
                if (value < bestCost * (1 - minImprovement)) {
                    System.arraycopy(candidate, 0, best, 0, best.length);
                    bestCost = value;
                    step[coordinate] = Math.min(maxStep, step[coordinate] * GROW);
                    triedOther = false;
                    missesSinceWin = 0;
                    wins++;
                } else {
                    missesSinceWin++;
                    miss();
                    if (missesSinceWin % MISSES_BEFORE_RECHECK == 0) {
                        recheckPending = true;
                    }
                }
                break;
        }
        candidate = null;
    }

    private void miss() {
        if (!triedOther) {
            direction = -direction;
            triedOther = true;
        } else {
            step[coordinate] = Math.sqrt(step[coordinate]);
            nextCoordinate();
        }
    }

    private void nextCoordinate() {
        coordinate = (coordinate + 1) % best.length;
        direction = 1;
        triedOther = false;
    }

    /** True when every step has become smaller than the minimum step. */
    boolean isDone() {
        for (double size : step) {
            if (size >= minStep) {
                return false;
            }
        }
        return true;
    }

    double[] best() {
        return best.clone();
    }

    double bestCost() {
        return bestCost;
    }

    double startCost() {
        return startCost;
    }

    int evaluations() {
        return evaluations;
    }

    int wins() {
        return wins;
    }

    private static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }
}
