package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.Vector2d;

/** Code that runs once while a {@link PathChain} is being followed. */
public final class PathCallback {
    private enum Trigger {
        PARAMETRIC,
        TEMPORAL,
        PROXIMITY
    }

    private final Trigger trigger;
    private final int pathIndex;
    private final double value;
    private final Vector2d point;
    private final Runnable action;

    private PathCallback(Trigger trigger, int pathIndex, double value, Vector2d point, Runnable action) {
        this.trigger = trigger;
        this.pathIndex = pathIndex;
        this.value = value;
        this.point = point;
        this.action = action;
    }

    /** Runs when the robot passes parameter t (0 to 1) of path {@code pathIndex}. */
    public static PathCallback atT(int pathIndex, double t, Runnable action) {
        return new PathCallback(Trigger.PARAMETRIC, pathIndex, t, null, action);
    }

    /** Runs {@code seconds} after path {@code pathIndex} starts. */
    public static PathCallback afterSeconds(int pathIndex, double seconds, Runnable action) {
        return new PathCallback(Trigger.TEMPORAL, pathIndex, seconds, null, action);
    }

    /** Runs when the robot comes within {@code radius} inches of {@code point}. */
    public static PathCallback near(Vector2d point, double radius, Runnable action) {
        return new PathCallback(Trigger.PROXIMITY, -1, radius, point, action);
    }

    /**
     * @param currentPath   index of the path being followed
     * @param t             parameter on that path
     * @param secondsOnPath time since that path started
     */
    public boolean isDue(int currentPath, double t, double secondsOnPath, Vector2d robotPosition) {
        switch (trigger) {
            case PARAMETRIC:
                return currentPath > pathIndex || (currentPath == pathIndex && t >= value);
            case TEMPORAL:
                return currentPath > pathIndex || (currentPath == pathIndex && secondsOnPath >= value);
            default:
                return robotPosition.distanceTo(point) <= value;
        }
    }

    /** Parametric and timed callbacks still run if the chain finishes first; proximity ones do not. */
    public boolean runsAtFinish() {
        return trigger != Trigger.PROXIMITY;
    }

    public void run() {
        action.run();
    }
}
