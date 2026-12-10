package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Vector2d;

/** Decides which way the robot faces at each point of a path. */
public interface HeadingInterpolator {
    /** Target heading in radians at parameter t of {@code curve}. */
    double headingAt(double t, Curve curve);

    /** Always face {@code heading}. */
    static HeadingInterpolator constant(double heading) {
        return (t, curve) -> heading;
    }

    /** Turn from {@code start} to {@code end} over the whole path, the short way round. */
    static HeadingInterpolator linear(double start, double end) {
        return linear(start, end, 1.0);
    }

    /** Turn from {@code start} to {@code end}, finishing the turn at {@code endT} (0 to 1). */
    static HeadingInterpolator linear(double start, double end, double endT) {
        double turn = MathUtil.angleDifference(end, start);
        double finish = MathUtil.clamp(endT, 1e-3, 1);
        return (t, curve) -> MathUtil.normalizeAngle(start + turn * MathUtil.clamp(t / finish, 0, 1));
    }

    /** Face the direction of travel. */
    static HeadingInterpolator tangent() {
        return (t, curve) -> curve.tangent(t).angle();
    }

    /** Drive backwards along the path. */
    static HeadingInterpolator reversedTangent() {
        return (t, curve) -> MathUtil.normalizeAngle(curve.tangent(t).angle() + Math.PI);
    }

    /** Keep the robot's front pointed at a field point while driving, for example the HIVE. */
    static HeadingInterpolator facingPoint(Vector2d target) {
        return facingPoint(target, 0);
    }

    /** Keep facing {@code target} plus an offset; use Math.PI to point the back of the robot at it. */
    static HeadingInterpolator facingPoint(Vector2d target, double offset) {
        return (t, curve) -> {
            Vector2d point = curve.point(t);
            return MathUtil.normalizeAngle(Math.atan2(target.y - point.y, target.x - point.x) + offset);
        };
    }

    /**
     * Different headings on different parts of one path, for example tangent for the first half
     * and a constant heading for the second: {@code piecewise(segment(0, 0.5, tangent()), segment(0.5, 1, constant(h)))}.
     * Inside each segment, t runs from 0 to 1 again, so linear() turns within its own segment.
     */
    static HeadingInterpolator piecewise(Segment... segments) {
        if (segments.length == 0) {
            throw new IllegalArgumentException("piecewise() needs at least one segment");
        }
        Segment[] ordered = segments.clone();
        return (t, curve) -> {
            for (Segment segment : ordered) {
                if (t <= segment.endT) {
                    return segment.headingAt(t, curve);
                }
            }
            return ordered[ordered.length - 1].headingAt(t, curve);
        };
    }

    static Segment segment(double startT, double endT, HeadingInterpolator interpolator) {
        return new Segment(startT, endT, interpolator);
    }

    /** One part of a {@link #piecewise} heading. */
    final class Segment {
        final double startT;
        final double endT;
        final HeadingInterpolator interpolator;

        Segment(double startT, double endT, HeadingInterpolator interpolator) {
            if (endT <= startT) {
                throw new IllegalArgumentException("A segment must end after it starts");
            }
            this.startT = startT;
            this.endT = endT;
            this.interpolator = interpolator;
        }

        double headingAt(double t, Curve curve) {
            double local = MathUtil.clamp((t - startT) / (endT - startT), 0, 1);
            return interpolator.headingAt(local, new SubCurve(curve, startT, endT));
        }
    }
}
