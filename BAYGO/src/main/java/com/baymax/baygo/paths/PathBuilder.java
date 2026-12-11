package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

import java.util.ArrayList;
import java.util.List;

/**
 * Builds a {@link PathChain} segment by segment, starting where the robot starts:
 * <pre>
 * PathChain toPickup = new PathBuilder(START)
 *         .lineTo(SCORE)
 *         .curveTo(new Pose(60, 30), PICKUP).tangentHeading()
 *         .atT(0.5, intake::start)
 *         .build();
 * </pre>
 * Each segment turns the robot from the previous heading to the heading of its end pose.
 * Heading, power and callback methods apply to the segment added just before them.
 */
public class PathBuilder {
    private final List<Path> paths = new ArrayList<>();
    private final List<PathCallback> callbacks = new ArrayList<>();
    private Pose lastPose;
    private String name = "";

    public PathBuilder(Pose start) {
        lastPose = start;
    }

    public PathBuilder lineTo(Pose end) {
        return add(Path.line(lastPose, end));
    }

    public PathBuilder curveTo(Pose control, Pose end) {
        return add(Path.curve(lastPose, control, end));
    }

    public PathBuilder curveTo(Pose control1, Pose control2, Pose end) {
        return add(Path.curve(lastPose, control1, control2, end));
    }

    /** Adds any path. It should start where the previous segment ended. */
    public PathBuilder addPath(Path path) {
        return add(path);
    }

    public PathBuilder constantHeading(double heading) {
        last().setConstantHeading(heading);
        return refreshEnd();
    }

    public PathBuilder linearHeading(double start, double end) {
        last().setLinearHeading(start, end);
        return refreshEnd();
    }

    public PathBuilder linearHeading(double start, double end, double endT) {
        last().setLinearHeading(start, end, endT);
        return refreshEnd();
    }

    public PathBuilder tangentHeading() {
        last().setTangentHeading();
        return refreshEnd();
    }

    public PathBuilder reversedTangentHeading() {
        last().setReversedTangentHeading();
        return refreshEnd();
    }

    /** Keep facing a field point (for example the HIVE) while driving the last segment. */
    public PathBuilder facingPoint(Vector2d target) {
        last().setFacingPoint(target);
        return refreshEnd();
    }

    /** Any heading rule for the last segment, for example HeadingInterpolator.piecewise(...). */
    public PathBuilder heading(HeadingInterpolator interpolator) {
        last().setHeadingInterpolator(interpolator);
        return refreshEnd();
    }

    /** End tolerances for the last segment (used when it ends the chain). */
    public PathBuilder endTolerances(double positionInches, double headingRadians) {
        last().setEndTolerances(positionInches, headingRadians);
        return this;
    }

    /** End timeout for the last segment (used when it ends the chain). */
    public PathBuilder endTimeout(double seconds) {
        last().setEndTimeout(seconds);
        return this;
    }

    /** Braking strength for the last segment. */
    public PathBuilder brakingStrength(double strength) {
        last().setBrakingStrength(strength);
        return this;
    }

    /** Speed-up limit for the last segment (in/s^2), for a gentle start. Braking is not limited. */
    public PathBuilder maxAcceleration(double inchesPerSecondSquared) {
        last().setMaxAcceleration(inchesPerSecondSquared);
        return this;
    }

    /** Limits motor power on the last segment, for example 0.5 next to a wall. */
    public PathBuilder maxPower(double power) {
        last().setMaxPower(power);
        return this;
    }

    /** Runs {@code action} once the robot is {@code t} (0 to 1) of the way along the last segment. */
    public PathBuilder atT(double t, Runnable action) {
        callbacks.add(PathCallback.atT(lastIndex(), t, action));
        return this;
    }

    /** Runs {@code action} a number of seconds after the last segment starts. */
    public PathBuilder afterSeconds(double seconds, Runnable action) {
        callbacks.add(PathCallback.afterSeconds(lastIndex(), seconds, action));
        return this;
    }

    /** Runs {@code action} when the robot gets within {@code radius} inches of {@code point}. */
    public PathBuilder whenNear(Pose point, double radius, Runnable action) {
        callbacks.add(PathCallback.near(point.position(), radius, action));
        return this;
    }

    /** Names the chain (for example "first shot") for the dashboard's test log and precision report. */
    public PathBuilder name(String chainName) {
        name = chainName == null ? "" : chainName;
        return this;
    }

    public PathChain build() {
        return new PathChain(paths, callbacks).named(name);
    }

    private PathBuilder add(Path path) {
        paths.add(path);
        lastPose = path.getEndPose();
        return this;
    }

    private PathBuilder refreshEnd() {
        lastPose = last().getEndPose();
        return this;
    }

    private Path last() {
        if (paths.isEmpty()) {
            throw new IllegalStateException("Add a segment (lineTo / curveTo) before setting its options");
        }
        return paths.get(paths.size() - 1);
    }

    private int lastIndex() {
        last();
        return paths.size() - 1;
    }
}
