package com.baymax.baygo.geometry;

import java.util.Locale;

/**
 * Robot position on the field in inches and heading in radians (counter-clockwise positive).
 * Poses are immutable: every method returns a new pose.
 */
public final class Pose {
    public static final Pose ZERO = new Pose(0, 0, 0);

    public final double x;
    public final double y;
    public final double heading;

    public Pose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    /** A point without a heading, for example a curve control point. */
    public Pose(double x, double y) {
        this(x, y, 0);
    }

    /** Pose with the heading written in degrees: {@code Pose.degrees(24, 36, 90)}. */
    public static Pose degrees(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getHeading() {
        return heading;
    }

    public double getHeadingDegrees() {
        return Math.toDegrees(heading);
    }

    public Vector2d position() {
        return new Vector2d(x, y);
    }

    public Pose withHeading(double newHeading) {
        return new Pose(x, y, newHeading);
    }

    /** Moves the pose by a field-relative offset, keeping the heading. */
    public Pose plus(Vector2d offset) {
        return new Pose(x + offset.x, y + offset.y, heading);
    }

    public double distanceTo(Pose other) {
        return position().distanceTo(other.position());
    }

    /** Mirror image across the vertical line x = fieldWidth / 2 (for example red to blue). */
    public Pose mirrorX(double fieldWidth) {
        return new Pose(fieldWidth - x, y, MathUtil.normalizeAngle(Math.PI - heading));
    }

    /** Rotated 180 degrees about the field centre (BIOBUZZ: red pose to the matching blue pose). */
    public Pose rotate180(double fieldSize) {
        return new Pose(fieldSize - x, fieldSize - y, MathUtil.normalizeAngle(heading + Math.PI));
    }

    /** Field direction (radians) from this pose to {@code point}. */
    public double angleTo(Vector2d point) {
        return Math.atan2(point.y - y, point.x - x);
    }

    /** Mirror image across the horizontal line y = fieldHeight / 2. */
    public Pose mirrorY(double fieldHeight) {
        return new Pose(x, fieldHeight - y, MathUtil.normalizeAngle(-heading));
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.2f, %.2f, %.1f deg)", x, y, Math.toDegrees(heading));
    }
}
