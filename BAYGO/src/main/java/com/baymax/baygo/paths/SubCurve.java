package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Vector2d;

/** A slice [start, end] of another curve, re-parameterised to run from 0 to 1. */
final class SubCurve implements Curve {
    private final Curve parent;
    private final double start;
    private final double span;

    SubCurve(Curve parent, double start, double end) {
        this.parent = parent;
        this.start = start;
        this.span = end - start;
    }

    private double toParent(double t) {
        return start + MathUtil.clamp(t, 0, 1) * span;
    }

    @Override
    public Vector2d point(double t) {
        return parent.point(toParent(t));
    }

    @Override
    public Vector2d derivative(double t) {
        return parent.derivative(toParent(t)).times(span);
    }

    @Override
    public Vector2d secondDerivative(double t) {
        return parent.secondDerivative(toParent(t)).times(span * span);
    }

    @Override
    public double length() {
        return parent.lengthAt(start + span) - parent.lengthAt(start);
    }

    @Override
    public double lengthAt(double t) {
        return parent.lengthAt(toParent(t)) - parent.lengthAt(start);
    }

    @Override
    public double closestT(Vector2d target, double guess) {
        double parentT = parent.closestT(target, Double.isNaN(guess) ? Double.NaN : toParent(guess));
        return span <= 0 ? 0 : MathUtil.clamp((parentT - start) / span, 0, 1);
    }
}
