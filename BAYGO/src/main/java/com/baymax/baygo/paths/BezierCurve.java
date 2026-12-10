package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

/**
 * Bezier curve of any degree. The first control point is the start and the last is the end;
 * the points in between pull the curve toward them.
 */
public class BezierCurve implements Curve {
    private static final int LENGTH_SAMPLES = 200;
    private static final int SEARCH_SAMPLES = 50;
    private static final int NEWTON_ITERATIONS = 8;
    private static final double NEIGHBOR_STEP = 0.01;

    private final Vector2d[] controlPoints;
    private final Vector2d[] firstDerivativePoints;
    private final Vector2d[] secondDerivativePoints;
    private final double[] cumulativeLength;

    public BezierCurve(Vector2d... controlPoints) {
        if (controlPoints.length < 2) {
            throw new IllegalArgumentException("A Bezier curve needs at least 2 control points");
        }
        this.controlPoints = controlPoints.clone();
        firstDerivativePoints = differentiate(this.controlPoints);
        secondDerivativePoints = differentiate(firstDerivativePoints);
        cumulativeLength = buildLengthTable(this.controlPoints);
    }

    public BezierCurve(Pose... controlPoints) {
        this(toVectors(controlPoints));
    }

    public Vector2d[] getControlPoints() {
        return controlPoints.clone();
    }

    public Vector2d getStart() {
        return controlPoints[0];
    }

    public Vector2d getEnd() {
        return controlPoints[controlPoints.length - 1];
    }

    @Override
    public Vector2d point(double t) {
        return evaluate(controlPoints, t);
    }

    @Override
    public Vector2d derivative(double t) {
        return evaluate(firstDerivativePoints, t);
    }

    @Override
    public Vector2d secondDerivative(double t) {
        return evaluate(secondDerivativePoints, t);
    }

    @Override
    public double length() {
        return cumulativeLength[LENGTH_SAMPLES];
    }

    @Override
    public double lengthAt(double t) {
        double scaled = MathUtil.clamp(t, 0, 1) * LENGTH_SAMPLES;
        int index = Math.min((int) scaled, LENGTH_SAMPLES - 1);
        double fraction = scaled - index;
        return cumulativeLength[index] + (cumulativeLength[index + 1] - cumulativeLength[index]) * fraction;
    }

    @Override
    public double closestT(Vector2d target, double guess) {
        double t = Double.isNaN(guess) ? coarseSearch(target) : MathUtil.clamp(guess, 0, 1);
        double distance = squaredDistance(t, target);
        // Step off flat spots first (Newton cannot move where the derivative vanishes, e.g. at a
        // control point that sits on an end point).
        for (int probe = 0; probe < 25; probe++) {
            double ahead = Math.min(1, t + NEIGHBOR_STEP);
            double behind = Math.max(0, t - NEIGHBOR_STEP);
            double aheadDistance = squaredDistance(ahead, target);
            double behindDistance = squaredDistance(behind, target);
            if (aheadDistance < distance && aheadDistance <= behindDistance) {
                t = ahead;
                distance = aheadDistance;
            } else if (behindDistance < distance) {
                t = behind;
                distance = behindDistance;
            } else {
                break;
            }
        }
        for (int iteration = 0; iteration < NEWTON_ITERATIONS; iteration++) {
            Vector2d offset = point(t).minus(target);
            Vector2d first = derivative(t);
            // Newton's method on the slope of the squared distance.
            double slope = offset.dot(first);
            double secondOrder = first.dot(first) + offset.dot(secondDerivative(t));
            double step = secondOrder > 1e-9 ? -slope / secondOrder : -Math.signum(slope) * 0.01;
            double next = MathUtil.clamp(t + step, 0, 1);
            double nextDistance = squaredDistance(next, target);
            int halvings = 0;
            while (nextDistance > distance && halvings < 6) {
                next = (t + next) / 2;
                nextDistance = squaredDistance(next, target);
                halvings++;
            }
            if (nextDistance > distance) {
                return t;
            }
            boolean converged = Math.abs(next - t) < 1e-7;
            t = next;
            distance = nextDistance;
            if (converged) {
                return t;
            }
        }
        return t;
    }

    private double squaredDistance(double t, Vector2d target) {
        Vector2d offset = point(t).minus(target);
        return offset.dot(offset);
    }

    private double coarseSearch(Vector2d target) {
        double bestT = 0;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (int i = 0; i <= SEARCH_SAMPLES; i++) {
            double t = (double) i / SEARCH_SAMPLES;
            double distance = squaredDistance(t, target);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestT = t;
            }
        }
        return bestT;
    }

    private static double[] buildLengthTable(Vector2d[] points) {
        double[] table = new double[LENGTH_SAMPLES + 1];
        Vector2d previous = evaluate(points, 0);
        for (int i = 1; i <= LENGTH_SAMPLES; i++) {
            Vector2d current = evaluate(points, (double) i / LENGTH_SAMPLES);
            table[i] = table[i - 1] + current.distanceTo(previous);
            previous = current;
        }
        return table;
    }

    private static Vector2d[] differentiate(Vector2d[] points) {
        int degree = points.length - 1;
        if (degree == 0) {
            return new Vector2d[] {Vector2d.ZERO};
        }
        Vector2d[] result = new Vector2d[degree];
        for (int i = 0; i < degree; i++) {
            result[i] = points[i + 1].minus(points[i]).times(degree);
        }
        return result;
    }

    /** De Casteljau's algorithm: repeated linear interpolation, stable for any degree. */
    private static Vector2d evaluate(Vector2d[] points, double t) {
        int count = points.length;
        double[] xs = new double[count];
        double[] ys = new double[count];
        for (int i = 0; i < count; i++) {
            xs[i] = points[i].x;
            ys[i] = points[i].y;
        }
        for (int level = count - 1; level > 0; level--) {
            for (int i = 0; i < level; i++) {
                xs[i] += (xs[i + 1] - xs[i]) * t;
                ys[i] += (ys[i + 1] - ys[i]) * t;
            }
        }
        return new Vector2d(xs[0], ys[0]);
    }

    private static Vector2d[] toVectors(Pose[] poses) {
        Vector2d[] vectors = new Vector2d[poses.length];
        for (int i = 0; i < poses.length; i++) {
            vectors[i] = poses[i].position();
        }
        return vectors;
    }
}
