package com.baymax.baygo.actions;

/** Runs one action (usually a whole sequence). Call {@link #update()} every loop. */
public class ActionRunner {
    private Action current;
    private boolean started;

    /** Starts {@code action}, cancelling whatever was running before. */
    public void run(Action action) {
        cancel();
        current = action;
        started = false;
    }

    public void update() {
        if (current == null) {
            return;
        }
        Action running = current;
        if (!started) {
            running.start();
            started = true;
        }
        if (running.update() && running == current) {
            running.end(false);
            current = null;
        }
    }

    public boolean isBusy() {
        return current != null;
    }

    public void cancel() {
        if (current != null && started) {
            current.end(true);
        }
        current = null;
    }
}
