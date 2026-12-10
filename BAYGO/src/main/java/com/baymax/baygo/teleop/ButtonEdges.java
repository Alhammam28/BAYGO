package com.baymax.baygo.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Remembers every button of gamepad1 and gamepad2 from one loop to the next, so "pressed this
 * loop" can be told from "held". It reads the raw button fields, so the SDK's own aWasPressed()
 * and friends keep working for the rest of the OpMode. Call one of the update methods once per loop.
 * <pre>
 * buttons.update(gamepad1, gamepad2);
 * if (buttons.wasPressed(2, GamepadButton.A)) { ... }
 * </pre>
 */
public final class ButtonEdges {
    private static final GamepadButton[] BUTTONS = GamepadButton.values();

    private final boolean[][] down = new boolean[3][BUTTONS.length];
    private final boolean[][] before = new boolean[3][BUTTONS.length];

    /** Reads both gamepads (either may be null: its buttons count as released). */
    public void update(Gamepad gamepad1, Gamepad gamepad2) {
        for (int pad = 1; pad <= 2; pad++) {
            Gamepad gamepad = pad == 1 ? gamepad1 : gamepad2;
            for (GamepadButton button : BUTTONS) {
                int i = button.ordinal();
                before[pad][i] = down[pad][i];
                down[pad][i] = held(gamepad, button);
            }
        }
    }

    /**
     * From button values in the browser's standard layout (0 to 1, index =
     * {@link GamepadButton#standardIndex()}), as the laptop practice sends them. Either may be null.
     */
    public void update(double[] gamepad1, double[] gamepad2) {
        for (int pad = 1; pad <= 2; pad++) {
            double[] values = pad == 1 ? gamepad1 : gamepad2;
            for (GamepadButton button : BUTTONS) {
                int i = button.ordinal();
                int index = button.standardIndex();
                before[pad][i] = down[pad][i];
                down[pad][i] = values != null && index >= 0 && index < values.length
                        && values[index] > GamepadButton.TRIGGER_THRESHOLD;
            }
        }
    }

    /** True while the button is held down. Reads the raw fields, so the SDK's xWasPressed() keeps working. */
    public static boolean held(Gamepad gamepad, GamepadButton button) {
        if (gamepad == null || button == null) {
            return false;
        }
        switch (button) {
            case A:
                return gamepad.a || gamepad.cross;
            case B:
                return gamepad.b || gamepad.circle;
            case X:
                return gamepad.x || gamepad.square;
            case Y:
                return gamepad.y || gamepad.triangle;
            case LEFT_BUMPER:
                return gamepad.left_bumper;
            case RIGHT_BUMPER:
                return gamepad.right_bumper;
            case LEFT_TRIGGER:
                return gamepad.left_trigger > GamepadButton.TRIGGER_THRESHOLD;
            case RIGHT_TRIGGER:
                return gamepad.right_trigger > GamepadButton.TRIGGER_THRESHOLD;
            case BACK:
                return gamepad.back || gamepad.share;
            case START:
                return gamepad.start || gamepad.options;
            case LEFT_STICK_BUTTON:
                return gamepad.left_stick_button;
            case RIGHT_STICK_BUTTON:
                return gamepad.right_stick_button;
            case DPAD_UP:
                return gamepad.dpad_up;
            case DPAD_DOWN:
                return gamepad.dpad_down;
            case DPAD_LEFT:
                return gamepad.dpad_left;
            case DPAD_RIGHT:
                return gamepad.dpad_right;
            case TOUCHPAD:
                return gamepad.touchpad;
            default:
                return false;
        }
    }

    /** True while the button is held. {@code gamepad} is 1 or 2. */
    public boolean isDown(int gamepad, GamepadButton button) {
        return valid(gamepad, button) && down[gamepad][button.ordinal()];
    }

    /** True only on the loop the button went down. {@code gamepad} is 1 or 2. */
    public boolean wasPressed(int gamepad, GamepadButton button) {
        return valid(gamepad, button) && down[gamepad][button.ordinal()] && !before[gamepad][button.ordinal()];
    }

    /** True only on the loop the button came back up. */
    public boolean wasReleased(int gamepad, GamepadButton button) {
        return valid(gamepad, button) && !down[gamepad][button.ordinal()] && before[gamepad][button.ordinal()];
    }

    private static boolean valid(int gamepad, GamepadButton button) {
        return (gamepad == 1 || gamepad == 2) && button != null && button != GamepadButton.NONE;
    }
}
