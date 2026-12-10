package com.baymax.baygo.baymax;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * Fist bump. Ba-la-la-la-la: one solid bump, then five quick fading wiggles that run left and
 * right like fingers opening. A "well done" the drivers can feel (end of autonomous, parked,
 * a healthy self test).
 * <pre>
 * FistBump.play(gamepad1, gamepad2);
 * </pre>
 */
public final class FistBump {
    public static final String SOUND = "Ba-la-la-la-la";
    static final int BUMP_MS = 140;
    static final int PAUSE_MS = 90;
    static final int WIGGLE_MS = 70;
    static final int GAP_MS = 35;
    static final double[] WIGGLES = {0.9, 0.75, 0.6, 0.45, 0.3};

    private FistBump() {
    }

    /**
     * The steps {left motor 0 to 1, right motor 0 to 1, milliseconds}: bump, pause, then five fading
     * wiggles left - right - left - right - left. (Plain numbers, so it also works without the SDK.)
     */
    public static double[][] pattern() {
        double[][] steps = new double[2 + 2 * WIGGLES.length][];
        steps[0] = new double[] {1.0, 1.0, BUMP_MS};
        steps[1] = new double[] {0, 0, PAUSE_MS};
        for (int i = 0; i < WIGGLES.length; i++) {
            boolean left = i % 2 == 0;
            steps[2 + 2 * i] = new double[] {left ? WIGGLES[i] : 0, left ? 0 : WIGGLES[i], WIGGLE_MS};
            steps[3 + 2 * i] = new double[] {0, 0, GAP_MS};
        }
        return steps;
    }

    /** The pattern as an SDK rumble effect for gamepad.runRumbleEffect(...). */
    public static Gamepad.RumbleEffect effect() {
        Gamepad.RumbleEffect.Builder builder = new Gamepad.RumbleEffect.Builder();
        for (double[] step : pattern()) {
            builder.addStep(step[0], step[1], (int) step[2]);
        }
        return builder.build();
    }

    /** How long the whole fist bump takes, milliseconds. */
    public static int durationMs() {
        return BUMP_MS + PAUSE_MS + WIGGLES.length * (WIGGLE_MS + GAP_MS);
    }

    /** Fist bump on each gamepad (null ones are skipped). */
    public static void play(Gamepad... gamepads) {
        for (Gamepad gamepad : gamepads) {
            if (gamepad != null) {
                gamepad.runRumbleEffect(effect());
            }
        }
    }
}
