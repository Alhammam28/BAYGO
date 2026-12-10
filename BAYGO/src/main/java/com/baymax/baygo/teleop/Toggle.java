package com.baymax.baygo.teleop;

/** On/off switch driven by a button: {@code slowMode.update(gamepad1.aWasPressed())}. */
public class Toggle {
    private boolean state;

    public Toggle(boolean initialState) {
        state = initialState;
    }

    /** Flips the state when {@code pressed} is true and returns the current state. */
    public boolean update(boolean pressed) {
        if (pressed) {
            state = !state;
        }
        return state;
    }

    public boolean get() {
        return state;
    }

    public void set(boolean newState) {
        state = newState;
    }
}
