package com.baymax.baygo.dashboard;

/** The laptop practice simulator, driven from the dashboard page (see sim.PracticeRunner). */
public interface DashboardPractice {
    void start(String alliance);

    /** The page's gamepad (or keyboard) state as JSON: {axes: [...], buttons: [...]}. */
    void input(String state);

    void stop();

    boolean isRunning();

    /**
     * false: the sticks follow the screen (stick up = up the screen). true: driver-station view,
     * stick forward = away from your alliance wall.
     */
    default void setDriverView(boolean driverView) {
    }

    /** true: a defense robot comes and pushes (practice holding a spot). */
    default void setDefense(boolean on) {
    }

    /** The next start runs this driver challenge (an id from {@link #challengesJson()}, FREE = none) for this driver. */
    default void setChallenge(String challenge, String driver) {
    }

    /** The driver challenges and their leaderboards as JSON: {challenges: [{id, label, help, ..., board}]}. */
    default String challengesJson() {
        return "{\"challenges\":[]}";
    }

    /** How the last challenge ended ("Score 3: 7.4 s, 1st on the board"), "" when none ended yet. */
    default String lastResult() {
        return "";
    }
}
