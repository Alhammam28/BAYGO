package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.Vector2d;

/** A curve on the field, parameterised from t = 0 (start) to t = 1 (end). */
public interface Curve {
    Vector2d point(double t);

    /** First derivative with respect to t (points in the direction of travel). */
    Vector2d derivative(double t);

    Vector2d secondDerivative(double t);

    /** Total length in inches. */
    double length();

    /** Length from the start of the curve to parameter t, in inches. */
    double lengthAt(double t);

    /**
     * Parameter of the point on the curve closest to {@code target}. The search starts at
     * {@code guess}; pass {@code Double.NaN} to search the whole curve.
     */
    double closestT(Vector2d target, double guess);

    /** Unit direction of travel at t. */
    default Vector2d tangent(double t) {
        Vector2d direction = derivative(t);
        if (direction.norm() < 1e-9) {
            // Repeated control points make the derivative vanish at the ends: look slightly inside.
            double inside = t < 0.5 ? t + 1e-3 : t - 1e-3;
            direction = point(Math.max(t, inside)).minus(point(Math.min(t, inside)));
        }
        return direction.normalized();
    }

    /** Signed curvature in 1/inches: positive when the curve bends to the left. */
    default double curvature(double t) {
        Vector2d first = derivative(t);
        double speed = first.norm();
        if (speed < 1e-9) {
            return 0;
        }
        return first.cross(secondDerivative(t)) / (speed * speed * speed);
    }
}
