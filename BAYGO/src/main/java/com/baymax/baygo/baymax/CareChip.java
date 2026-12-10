package com.baymax.baygo.baymax;

/**
 * The chip in BAYMAX's slot decides how the robot drives in TeleOp (BaygoRobot, the chip button
 * swaps them). Like in the film, the healthcare chip never really leaves: stall protection, the
 * jam guards, the low battery care and every limit keep working with either chip.
 */
public enum CareChip {
    /** Tadashi's green chip: normal, careful driving (the default). */
    HEALTHCARE("healthcare", "#22c55e"),
    /** Hiro's red chip: defense. A straight stick for more push, full-speed turning and the stance. */
    KARATE("karate", "#ef4444");

    public final String label;
    /** Colour for the dashboard. */
    public final String color;

    CareChip(String label, String color) {
        this.label = label;
        this.color = color;
    }

    /** The other chip. */
    public CareChip other() {
        return this == HEALTHCARE ? KARATE : HEALTHCARE;
    }
}
