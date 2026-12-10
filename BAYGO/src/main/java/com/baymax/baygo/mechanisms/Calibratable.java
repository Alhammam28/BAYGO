package com.baymax.baygo.mechanisms;

/**
 * A mechanism whose zero and travel limits are set on the robot (TeamCode "BAYGO 14 - Zero &
 * Limits"): free it, move it to an end by hand (motors) or with the stick (servos), mark that end,
 * do the same at the other end, mark the zero (before or after the ends). The ends are kept in order
 * whichever is marked first.
 * <pre>
 * turret.setFree(true);          // coasts: turn it by hand
 * turret.setLimitHere(false);    // far right: the lower limit (clockwise is negative)
 * turret.setLimitHere(true);     // far left: the upper limit
 * turret.zeroHere();             // pointing forward: this is 0
 * </pre>
 */
public interface Calibratable {
    /** Units of the position and the limits: "deg" or "in". */
    String unit();

    /** Where it is now (units). */
    double position();

    double lowerLimit();

    double upperLimit();

    /** true: motors off and coasting (servos limp) so it moves by hand. false: hold where it is. */
    void setFree(boolean free);

    boolean isFree();

    /**
     * It is at its start position now (0 for a turret, the bottom for a slide): the count starts
     * here. Ends marked with setLimitHere stay at the same places on the robot; limits from the code
     * are counted from the zero, so they keep their numbers.
     */
    void zeroHere();

    /** The end of travel is here: the upper (true) or lower (false) limit. Kept in order. */
    void setLimitHere(boolean upper);

    /** The limits came back from the code: they are counted from the zero again (not marked places). */
    void forgetMarks();

    /** Moves with a stick (-1 to 1) for {@code dt} seconds, inside the limits. */
    void jog(double stick, double dt);

    /** Config field names of the lower and upper limit (and the zero, if the config keeps one) to save. */
    String[] calibrationFields();
}
