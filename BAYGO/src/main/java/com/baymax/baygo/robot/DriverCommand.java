package com.baymax.baygo.robot;

/**
 * One loop of driver input, independent of where it comes from (an FTC gamepad, or a laptop
 * gamepad in the practice simulator). Sticks are raw (-1 to 1, forward and left positive);
 * buttons are true only on the loop they were pressed. BaygoRobot.readButtons fills the buttons
 * in from the bindings in DriverControls.
 */
public final class DriverCommand {
    public double forward;
    public double left;
    /** Counter-clockwise positive. */
    public double turn;
    public boolean toggleFieldCentric;
    public boolean resetHeading;
    public boolean hiveTipped;
    public boolean toggleAim;
    /** Spot button pressed this loop: 0 to 3 (DriverControls.lock slot1 to slot4), -1 for none. */
    public int spot = -1;
    /** Spot button pressed with the teach button held: save that spot right here (0 to 3, -1 for none). */
    public int teachSpot = -1;
    public boolean snapUp;
    public boolean snapLeft;
    public boolean snapDown;
    public boolean snapRight;
    /** Held, not pressed. */
    public boolean slow;
    /** Swap the chip: HEALTHCARE / KARATE. */
    public boolean toggleChip;

    /** Out: rumble blips the robot asks for this loop (time warnings). */
    public int rumbleBlips;
    /** Out: gamepad (1 or 2) to rumble because the robot just locked on a spot, 0 for none. */
    public int lockRumble;
    /** Out: the chip just changed: 1 = HEALTHCARE (one soft hum), 2 = KARATE (two sharp hits), 0 = no change. */
    public int chipRumble;
    /** Out: fist bump both drivers (for example parked and locked). */
    public boolean fistBump;
    /** Out: BAYMAX just said Ow and Controls/baymax/owRumble is on. */
    public boolean owRumble;
}
