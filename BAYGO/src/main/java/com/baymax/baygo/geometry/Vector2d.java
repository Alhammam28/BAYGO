package com.baymax.baygo.geometry;

import java.util.Locale;

/** Immutable 2D vector. Distances are inches unless a method says otherwise. */
public final class Vector2d {
    public static final Vector2d ZERO = new Vector2d(0, 0);

    public final double x;
    public final double y;

    public Vector2d(double x, double y) {
        this.x = x;
        this.y = y;
    }

    /** Vector with the given length pointing at {@code angle} radians. */
    public static Vector2d polar(double length, double angle) {
        return new Vector2d(length * Math.cos(angle), length * Math.sin(angle));
    }

    public Vector2d plus(Vector2d other) {
        return new Vector2d(x + other.x, y + other.y);
    }

    public Vector2d minus(Vector2d other) {
        return new Vector2d(x - other.x, y - other.y);
    }

    public Vector2d times(double scalar) {
        return new Vector2d(x * scalar, y * scalar);
    }

    public double dot(Vector2d other) {
        return x * other.x + y * other.y;
    }

    /** z component of the 3D cross product: positive when {@code other} is counter-clockwise. */
    public double cross(Vector2d other) {
        return x * other.y - y * other.x;
    }

    public double norm() {
        return Math.sqrt(x * x + y * y);
    }

    /** Direction of the vector in radians. */
    public double angle() {
        return Math.atan2(y, x);
    }

    /** Unit vector in the same direction, or zero for a zero vector. */
    public Vector2d normalized() {
        double length = norm();
        return length < 1e-12 ? ZERO : new Vector2d(x / length, y / length);
    }

    /** Rotates counter-clockwise by {@code radians}. */
    public Vector2d rotate(double radians) {
        double cos = Math.cos(radians);
        double sin = Math.sin(radians);
        return new Vector2d(x * cos - y * sin, x * sin + y * cos);
    }

    /** This vector turned 90 degrees to the left. */
    public Vector2d perpendicular() {
        return new Vector2d(-y, x);
    }

    /** Rotated 180 degrees about the field centre. */
    public Vector2d rotate180(double fieldSize) {
        return new Vector2d(fieldSize - x, fieldSize - y);
    }

    /** Field direction (radians) from this point to {@code other}. */
    public double angleTo(Vector2d other) {
        return Math.atan2(other.y - y, other.x - x);
    }

    public double distanceTo(Vector2d other) {
        double dx = x - other.x;
        double dy = y - other.y;
        return Math.sqrt(dx * dx + dy * dy);
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.2f, %.2f)", x, y);
    }
}
