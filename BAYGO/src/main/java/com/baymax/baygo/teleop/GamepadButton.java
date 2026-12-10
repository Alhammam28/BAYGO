package com.baymax.baygo.teleop;

/**
 * Any button of an FTC gamepad, so a button can be chosen in the settings and on the dashboard
 * instead of being written into the code. PlayStation names: A = cross, B = circle, X = square,
 * Y = triangle, BACK = share, START = options. A trigger counts as pressed past half way.
 * Reading a real gamepad: {@link ButtonEdges#held(com.qualcomm.robotcore.hardware.Gamepad, GamepadButton)}
 * (kept out of this enum so it also loads without the FTC SDK, for example in the laptop app's tests).
 */
public enum GamepadButton {
    /** No button: the job is switched off. */
    NONE(-1, "none"),
    A(0, "A"),
    B(1, "B"),
    X(2, "X"),
    Y(3, "Y"),
    LEFT_BUMPER(4, "LB"),
    RIGHT_BUMPER(5, "RB"),
    LEFT_TRIGGER(6, "LT"),
    RIGHT_TRIGGER(7, "RT"),
    BACK(8, "BACK"),
    START(9, "START"),
    /** Pressing the left stick down (L3). */
    LEFT_STICK_BUTTON(10, "L3"),
    /** Pressing the right stick down (R3). */
    RIGHT_STICK_BUTTON(11, "R3"),
    DPAD_UP(12, "D-pad up"),
    DPAD_DOWN(13, "D-pad down"),
    DPAD_LEFT(14, "D-pad left"),
    DPAD_RIGHT(15, "D-pad right"),
    /** PS4 / PS5 touchpad click (no such button on Logitech pads or in the laptop practice). */
    TOUCHPAD(-1, "touchpad");

    /** A trigger counts as a pressed button past this much travel. */
    public static final double TRIGGER_THRESHOLD = 0.5;

    private final int standardIndex;
    private final String label;

    GamepadButton(int standardIndex, String label) {
        this.standardIndex = standardIndex;
        this.label = label;
    }

    /** Index in the browser's standard gamepad layout (laptop practice), or -1 when it has none. */
    public int standardIndex() {
        return standardIndex;
    }

    /** Short name for the Driver Station: "A", "LB", "R3", "D-pad up". */
    public String label() {
        return label;
    }
}
