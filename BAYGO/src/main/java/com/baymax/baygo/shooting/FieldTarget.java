package com.baymax.baygo.shooting;

import com.baymax.baygo.geometry.Vector2d;

import java.util.Locale;

/** A point to shoot at: field position (inches) and height above the tiles (inches). */
public final class FieldTarget {
    public final double x;
    public final double y;
    public final double height;

    public FieldTarget(double x, double y, double height) {
        this.x = x;
        this.y = y;
        this.height = height;
    }

    public Vector2d position() {
        return new Vector2d(x, y);
    }

    public FieldTarget rotate180(double fieldSize) {
        return new FieldTarget(fieldSize - x, fieldSize - y, height);
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.2f, %.2f, h %.1f)", x, y, height);
    }
}
