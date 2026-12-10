package com.baymax.baygo.util;

/** Time source. The follower takes one so tests can run on simulated time. */
public interface Clock {
    /** Real time from {@link System#nanoTime()}. */
    Clock SYSTEM = new Clock() {
        @Override
        public double seconds() {
            return System.nanoTime() * 1e-9;
        }
    };

    /** Seconds since an arbitrary fixed moment. */
    double seconds();
}
