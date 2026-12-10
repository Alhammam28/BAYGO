package com.baymax.baygo;

import com.baymax.baygo.util.Clock;

/** Clock that only moves when a test says so. */
public final class ManualClock implements Clock {
    private double time;

    @Override
    public double seconds() {
        return time;
    }

    public void advance(double seconds) {
        time += seconds;
    }
}
