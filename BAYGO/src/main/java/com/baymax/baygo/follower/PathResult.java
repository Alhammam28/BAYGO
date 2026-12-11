package com.baymax.baygo.follower;

import com.baymax.baygo.geometry.Pose;

import java.util.Locale;

/**
 * How one path chain ended: where it should have stopped, where the robot really stopped, how
 * long it took. The follower keeps the last few ({@link Follower#getPathResults()}); the
 * dashboard's Tests tab turns them into the test log and the precision report.
 */
public final class PathResult {
    /** How the chain ended. */
    public enum Ending {
        /** Within the end tolerances and nearly still: the normal end. */
        SETTLED,
        /** Stopped making progress near the end for endTimeout, or ran out of end time. */
        GAVE_UP,
        /** Blocked on the way (stuckTimeout): the chain was dropped and the robot holds where it is. */
        STUCK
    }

    /** The chain's name ({@code PathBuilder.name("first shot")}), or "" when it has none. */
    public final String name;
    /** Counts every chain this follower finished, from 1. */
    public final int number;
    /** End pose of the chain. */
    public final Pose target;
    /** Where the robot was when the chain ended. */
    public final Pose pose;
    /** Distance from the target (inches). */
    public final double positionError;
    /** Heading error, target minus robot (radians). */
    public final double headingError;
    /** From followPath to the end (seconds). */
    public final double seconds;
    public final Ending ending;
    /** Follower clock time at the end (seconds). */
    public final double time;

    public PathResult(String name, int number, Pose target, Pose pose, double headingError, double seconds, Ending ending, double time) {
        this.name = name == null ? "" : name;
        this.number = number;
        this.target = target;
        this.pose = pose;
        this.positionError = target.distanceTo(pose);
        this.headingError = headingError;
        this.seconds = seconds;
        this.ending = ending;
        this.time = time;
    }

    /** The name, or "path N" for a chain without one. */
    public String label() {
        return name.isEmpty() ? "path " + number : name;
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "%s: %.2f in, %.1f deg off after %.2f s (%s)", label(), positionError,
                Math.toDegrees(headingError), seconds, ending);
    }
}
