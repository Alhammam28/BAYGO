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
}
