package com.baymax.baygo;

/**
 * BAYGO - path following and driver helpers for FTC robots, by the BAYMAX Robotics Team
 * (FTC #38501, Misrata, Libya - baymaxftc.com).
 *
 * <p>Units everywhere: inches, radians (counter-clockwise positive) and seconds.
 */
public final class Baygo {
    public static final String VERSION = "2.6.0-alpha1";
    public static final String TEAM_NAME = "BAYMAX Robotics Team";
    public static final int TEAM_NUMBER = 38501;
    public static final String WEBSITE = "baymaxftc.com";

    private Baygo() {
    }

    /** One line for the Driver Station: "BAYMAX Robotics Team · FTC #38501 · BAYGO 2.6.0-alpha1". */
    public static String banner() {
        return TEAM_NAME + " \u00b7 FTC #" + TEAM_NUMBER + " \u00b7 BAYGO " + VERSION;
    }
}
