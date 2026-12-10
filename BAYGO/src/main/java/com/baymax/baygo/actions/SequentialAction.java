package com.baymax.baygo.actions;

/** Runs actions one after another; instant actions chain within the same loop. */
final class SequentialAction implements Action {
    private final Action[] actions;
    private int index;
    private boolean currentStarted;

    SequentialAction(Action[] actions) {
        this.actions = actions.clone();
    }

    @Override
    public void start() {
        index = 0;
        currentStarted = false;
    }

    @Override
    public boolean update() {
        while (index < actions.length) {
            Action current = actions[index];
            if (!currentStarted) {
                current.start();
                currentStarted = true;
            }
            if (!current.update()) {
                return false;
            }
            current.end(false);
            index++;
            currentStarted = false;
        }
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && index < actions.length && currentStarted) {
            actions[index].end(true);
        }
    }
}
