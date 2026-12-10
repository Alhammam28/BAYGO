package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

/** One curve plus how the robot should face while driving it. */
public class Path {
    private final Curve curve;
    private HeadingInterpolator heading;
    private double maxPower = Double.NaN;
    private double endPositionTolerance = Double.NaN;
    private double endHeadingTolerance = Double.NaN;
    private double endTimeout = Double.NaN;
    private double brakingStrength = Double.NaN;
    private double maxAcceleration = Double.NaN;

    public Path(Curve curve, HeadingInterpolator heading) {
        this.curve = curve;
        this.heading = heading;
    }

    /** Straight line; the robot turns from the start heading to the end heading on the way. */
    public static Path line(Pose start, Pose end) {
        return new Path(new BezierLine(start, end), HeadingInterpolator.linear(start.heading, end.heading));
    }

    /** Curve pulled toward {@code control}; the heading turns from start to end heading. */
    public static Path curve(Pose start, Pose control, Pose end) {
        return new Path(
                new BezierCurve(start, control, end),
                HeadingInterpolator.linear(start.heading, end.heading));
    }

    /** Curve with two control points, for S-shapes and gentler turns. */
    public static Path curve(Pose start, Pose control1, Pose control2, Pose end) {
        return new Path(
                new BezierCurve(start, control1, control2, end),
                HeadingInterpolator.linear(start.heading, end.heading));
    }

    public Curve getCurve() {
        return curve;
    }

    public HeadingInterpolator getHeadingInterpolator() {
        return heading;
    }

    public double getHeadingGoal(double t) {
        return heading.headingAt(t, curve);
    }

    public double length() {
        return curve.length();
    }

    public Vector2d getStartPoint() {
        return curve.point(0);
    }

    public Vector2d getEndPoint() {
        return curve.point(1);
    }

    /** End point together with the heading the robot should have there. */
    public Pose getEndPose() {
        Vector2d end = getEndPoint();
        return new Pose(end.x, end.y, getHeadingGoal(1));
    }

    /** Power limit for this path only, or NaN to use the follower's limit. */
    public double getMaxPower() {
        return maxPower;
    }

    public Path setHeadingInterpolator(HeadingInterpolator interpolator) {
        heading = interpolator;
        return this;
    }

    public Path setConstantHeading(double headingRadians) {
        return setHeadingInterpolator(HeadingInterpolator.constant(headingRadians));
    }

    public Path setLinearHeading(double start, double end) {
        return setHeadingInterpolator(HeadingInterpolator.linear(start, end));
    }

    public Path setLinearHeading(double start, double end, double endT) {
        return setHeadingInterpolator(HeadingInterpolator.linear(start, end, endT));
    }

    public Path setTangentHeading() {
        return setHeadingInterpolator(HeadingInterpolator.tangent());
    }

    public Path setReversedTangentHeading() {
        return setHeadingInterpolator(HeadingInterpolator.reversedTangent());
    }

    public Path setMaxPower(double power) {
        maxPower = power;
        return this;
    }

    /** Keep facing a field point while driving this path. */
    public Path setFacingPoint(Vector2d target) {
        return setHeadingInterpolator(HeadingInterpolator.facingPoint(target));
    }

    /**
     * How close the robot must get when this is the last path of a chain (overrides the follower
     * constants). Looser tolerances finish sooner; tighter ones finish more precisely.
     */
    public Path setEndTolerances(double positionInches, double headingRadians) {
        endPositionTolerance = positionInches;
        endHeadingTolerance = headingRadians;
        return this;
    }

    /** How long the robot may sit still near the end before the path counts as done (seconds). */
    public Path setEndTimeout(double seconds) {
        endTimeout = seconds;
        return this;
    }

    /** Braking strength on this path (see FollowerConstants.brakingStrength); higher brakes later and harder. */
    public Path setBrakingStrength(double strength) {
        brakingStrength = strength;
        return this;
    }

    /**
     * Speed-up limit on this path (in/s^2): the drive power may only grow as fast as this
     * acceleration needs, for a gentle start. 0 or infinity: no limit. Braking is never limited.
     */
    public Path setMaxAcceleration(double inchesPerSecondSquared) {
        maxAcceleration = inchesPerSecondSquared;
        return this;
    }

    /** NaN when not set for this path (FollowerConstants.maxAcceleration is used). */
    public double getMaxAcceleration() {
        return maxAcceleration;
    }

    /** NaN when not set for this path. */
    public double getEndPositionTolerance() {
        return endPositionTolerance;
    }

    /** NaN when not set for this path. */
    public double getEndHeadingTolerance() {
        return endHeadingTolerance;
    }

    /** NaN when not set for this path. */
    public double getEndTimeout() {
        return endTimeout;
    }

    /** NaN when not set for this path. */
    public double getBrakingStrength() {
        return brakingStrength;
    }
}
