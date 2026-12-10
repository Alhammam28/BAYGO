package com.baymax.baygo.hardware;

/**
 * One servo as BAYGO sees it, so the same code runs on the robot (an FTC servo, see
 * {@link FtcServos}) and in the tests.
 */
public interface ServoIO {
    /** Name in the robot configuration. */
    String name();

    /** 0 to 1 across the pulse range. */
    void setPosition(double position);

    /** Pulse range in microseconds (where the hub supports it). */
    void setPulseRange(double minUs, double maxUs);

    /** false: no pulses, the servo goes limp (it can be moved by hand). true: pulses again. */
    void setEnabled(boolean enabled);

    void setReversed(boolean reversed);
}
