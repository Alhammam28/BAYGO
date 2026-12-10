package com.baymax.baygo;

import static org.junit.Assert.assertEquals;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.BezierCurve;
import com.baymax.baygo.paths.BezierLine;
import com.baymax.baygo.paths.HeadingInterpolator;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;

import org.junit.Test;

public class PathMathTest {
    private static final double EPS = 1e-6;

    @Test
    public void lineLengthAndProjection() {
        BezierLine line = new BezierLine(new Vector2d(0, 0), new Vector2d(30, 40));
        assertEquals(50, line.length(), 1e-6);
        // (-8, 6) is perpendicular to the line, so the closest point is the middle.
        assertEquals(0.5, line.closestT(new Vector2d(15 - 8, 20 + 6), Double.NaN), 1e-9);
        assertEquals(0, line.closestT(new Vector2d(-10, -10), 0.5), EPS);
        assertEquals(1, line.closestT(new Vector2d(100, 100), 0.5), EPS);
    }

    @Test
    public void quarterCircleLengthAndCurvature() {
        double radius = 24;
        double handle = 0.5522847498 * radius;
        BezierCurve arc = new BezierCurve(
                new Vector2d(radius, 0), new Vector2d(radius, handle),
                new Vector2d(handle, radius), new Vector2d(0, radius));
        assertEquals(Math.PI * radius / 2, arc.length(), 0.01);
        assertEquals(1 / radius, arc.curvature(0.5), 0.01 / radius);
        assertEquals(arc.length() / 2, arc.lengthAt(0.5), 0.01);
    }

    @Test
    public void closestPointMatchesBruteForce() {
        BezierCurve curve = new BezierCurve(
                new Vector2d(0, 0), new Vector2d(30, 0), new Vector2d(30, 30), new Vector2d(60, 30));
        Vector2d[] targets = {new Vector2d(28, 8), new Vector2d(5, -4), new Vector2d(45, 40), new Vector2d(31, 17)};
        for (Vector2d target : targets) {
            double t = curve.closestT(target, Double.NaN);
            double best = Double.MAX_VALUE;
            for (int i = 0; i <= 20000; i++) {
                best = Math.min(best, curve.point(i / 20000.0).distanceTo(target));
            }
            assertEquals("target " + target, best, curve.point(t).distanceTo(target), 1e-3);
        }
    }

    @Test
    public void closestPointTracksAlongTheCurve() {
        BezierCurve curve = new BezierCurve(new Vector2d(0, 0), new Vector2d(40, 0), new Vector2d(40, 40));
        double guess = Double.NaN;
        for (int i = 0; i <= 100; i++) {
            double t = i / 100.0;
            Vector2d nearby = curve.point(t).plus(curve.tangent(t).perpendicular().times(1.5));
            guess = curve.closestT(nearby, guess);
            assertEquals("step " + i, t, guess, 0.02);
        }
    }

    @Test
    public void angleHelpers() {
        assertEquals(Math.PI, MathUtil.normalizeAngle(Math.PI), EPS);
        assertEquals(Math.PI, MathUtil.normalizeAngle(-Math.PI), EPS);
        assertEquals(-Math.PI / 2, MathUtil.normalizeAngle(3 * Math.PI / 2), EPS);
        assertEquals(Math.toRadians(20), MathUtil.angleDifference(Math.toRadians(10), Math.toRadians(-10)), EPS);
        assertEquals(Math.toRadians(20), MathUtil.angleDifference(Math.toRadians(-170), Math.toRadians(170)), EPS);
    }

    @Test
    public void headingInterpolation() {
        Path shortWay = Path.line(Pose.degrees(0, 0, 170), Pose.degrees(10, 0, -170));
        assertEquals(Math.PI, Math.abs(shortWay.getHeadingGoal(0.5)), 1e-9);

        Path upward = new Path(new BezierLine(new Vector2d(0, 0), new Vector2d(0, 10)), HeadingInterpolator.tangent());
        assertEquals(Math.PI / 2, upward.getHeadingGoal(0.3), EPS);

        HeadingInterpolator early = HeadingInterpolator.linear(0, Math.PI / 2, 0.5);
        assertEquals(Math.PI / 4, early.headingAt(0.25, null), EPS);
        assertEquals(Math.PI / 2, early.headingAt(0.6, null), EPS);
    }

    @Test
    public void builderContinuesFromLastPose() {
        PathChain chain = new PathBuilder(Pose.degrees(0, 0, 0))
                .lineTo(Pose.degrees(24, 0, 90))
                .curveTo(new Pose(48, 0), Pose.degrees(48, 24, 90)).tangentHeading()
                .lineTo(Pose.degrees(48, 48, 180))
                .build();
        assertEquals(3, chain.size());
        assertEquals(24, chain.getPath(1).getStartPoint().x, EPS);
        assertEquals(Math.PI / 2, chain.getPath(1).getHeadingGoal(1), 1e-3);
        assertEquals(chain.getPath(1).length() + chain.getPath(2).length(), chain.lengthAfter(0), EPS);
        assertEquals(Math.PI, Math.abs(chain.getEndPose().heading), EPS);
    }
}
