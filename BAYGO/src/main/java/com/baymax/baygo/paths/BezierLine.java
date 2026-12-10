package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

/** Straight line from start to end. */
public class BezierLine extends BezierCurve {
    public BezierLine(Vector2d start, Vector2d end) {
        super(start, end);
    }

    public BezierLine(Pose start, Pose end) {
        super(start, end);
    }

    /** Exact projection onto the line; no iteration needed. */
    @Override
    public double closestT(Vector2d target, double guess) {
        Vector2d start = getStart();
        Vector2d direction = getEnd().minus(start);
        double lengthSquared = direction.dot(direction);
        if (lengthSquared < 1e-12) {
            return 1;
        }
        return MathUtil.clamp(target.minus(start).dot(direction) / lengthSquared, 0, 1);
    }
}
