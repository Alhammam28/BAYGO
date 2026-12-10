package com.baymax.baygo.actions;

/**
 * One step of an autonomous routine: driving a path, waiting, moving a mechanism...
 * Build routines from steps with {@link Actions} and run them with an {@link ActionRunner}.
 */
public interface Action {
    /** Called once, just before the first {@link #update()}. */
    default void start() {
    }

    /** Called every loop. Return true when the action is finished. */
    boolean update();

    /** Called once when the action finishes, or with true when it is cancelled. */
    default void end(boolean interrupted) {
    }
}
