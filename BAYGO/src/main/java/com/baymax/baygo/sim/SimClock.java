package com.baymax.baygo.sim;

import com.baymax.baygo.util.Clock;

/** A clock that only moves when the simulation says so. */
public class SimClock implements Clock {
    private double time;

    @Override
    public double seconds() {
        return time;
    }

    public void advance(double seconds) {
        time += seconds;
    }
}
