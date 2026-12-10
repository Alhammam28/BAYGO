package com.baymax.baygo.actions;

/** Runs actions together: until all finish, or (as a race) until the first one finishes. */
final class ParallelAction implements Action {
    private final Action[] actions;
    private final boolean race;
    private boolean[] finished;

    ParallelAction(Action[] actions, boolean race) {
        this.actions = actions.clone();
        this.race = race;
    }

    @Override
    public void start() {
        finished = new boolean[actions.length];
        for (Action action : actions) {
            action.start();
        }
    }

    @Override
    public boolean update() {
        boolean allDone = true;
        boolean anyDone = false;
        for (int i = 0; i < actions.length; i++) {
            if (finished[i]) {
                anyDone = true;
                continue;
            }
            if (actions[i].update()) {
                actions[i].end(false);
                finished[i] = true;
                anyDone = true;
            } else {
                allDone = false;
            }
        }
        if (race && anyDone && !allDone) {
            cancelUnfinished();
            return true;
        }
        return allDone;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) {
            cancelUnfinished();
        }
    }

    private void cancelUnfinished() {
        for (int i = 0; i < actions.length; i++) {
            if (!finished[i]) {
                actions[i].end(true);
                finished[i] = true;
            }
        }
    }
}
