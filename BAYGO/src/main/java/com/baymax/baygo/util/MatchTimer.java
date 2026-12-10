package com.baymax.baygo.util;

import java.util.HashSet;
import java.util.Locale;
import java.util.Set;

/** Counts down a match period and announces moments like "30 seconds left" exactly once. */
public class MatchTimer {
    public static final double AUTO_SECONDS = 30;
    public static final double TELEOP_SECONDS = 120;

    private final double length;
    private final Clock clock;
    private final Set<Double> announced = new HashSet<>();
    private double startTime = Double.NaN;

    public MatchTimer(double lengthSeconds, Clock clock) {
        this.length = lengthSeconds;
        this.clock = clock;
    }

    public static MatchTimer forAuto() {
        return new MatchTimer(AUTO_SECONDS, Clock.SYSTEM);
    }

    public static MatchTimer forTeleOp() {
        return new MatchTimer(TELEOP_SECONDS, Clock.SYSTEM);
    }

    public void start() {
        startTime = clock.seconds();
        announced.clear();
    }

    public boolean isStarted() {
        return !Double.isNaN(startTime);
    }

    public double elapsed() {
        return isStarted() ? clock.seconds() - startTime : 0;
    }

    public double remaining() {
        return Math.max(0, length - elapsed());
    }

    /** True once, the first time the remaining time drops to {@code secondsLeft} or below. */
    public boolean justReached(double secondsLeft) {
        if (!isStarted() || remaining() > secondsLeft || announced.contains(secondsLeft)) {
            return false;
        }
        announced.add(secondsLeft);
        return true;
    }

    /** Remaining time as m:ss. */
    public String format() {
        int seconds = (int) Math.ceil(remaining());
        return String.format(Locale.US, "%d:%02d", seconds / 60, seconds % 60);
    }
}
