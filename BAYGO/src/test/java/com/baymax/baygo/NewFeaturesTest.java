package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.FieldTransform;
import com.baymax.baygo.localization.Odometry;
import com.baymax.baygo.paths.BezierCurve;
import com.baymax.baygo.paths.BezierLine;
import com.baymax.baygo.paths.HeadingInterpolator;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.shooting.FieldTarget;
import com.baymax.baygo.shooting.ShotSolution;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.shooting.ShotTable;
import com.baymax.baygo.shooting.TurretMath;
import com.baymax.baygo.util.MatchTimer;

import org.junit.Test;

public class NewFeaturesTest {
    private static final double EPS = 1e-6;

    @Test
    public void facingPointLooksAtTheTarget() {
        Path path = new Path(new BezierLine(new Vector2d(0, 0), new Vector2d(40, 0)),
                HeadingInterpolator.facingPoint(new Vector2d(20, 20)));
        assertEquals(Math.toRadians(45), path.getHeadingGoal(0), EPS);
        assertEquals(Math.toRadians(90), path.getHeadingGoal(0.5), EPS);
        assertEquals(Math.toRadians(135), path.getHeadingGoal(1), EPS);
    }

    @Test
    public void piecewiseHeadingSwitchesHalfway() {
        HeadingInterpolator heading = HeadingInterpolator.piecewise(
                HeadingInterpolator.segment(0, 0.5, HeadingInterpolator.tangent()),
                HeadingInterpolator.segment(0.5, 1, HeadingInterpolator.linear(0, Math.PI / 2)));
        BezierCurve curve = new BezierCurve(new Vector2d(0, 0), new Vector2d(30, 0), new Vector2d(30, 30));
        assertEquals(curve.tangent(0.25).angle(), heading.headingAt(0.25, curve), 1e-6);
        assertEquals(0, heading.headingAt(0.5 + 1e-9, curve), 1e-6);
        assertEquals(Math.PI / 4, heading.headingAt(0.75, curve), 1e-6);
        assertEquals(Math.PI / 2, heading.headingAt(1, curve), 1e-6);
    }

    @Test
    public void turnToTurnsInPlace() {
        SimulatedRobot robot = new SimulatedRobot();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        follower.setStartingPose(new Pose(10, 10, 0));
        follower.turnToDegrees(120);
        while (follower.isBusy() && robot.clock.seconds() < 4) {
            follower.update();
            robot.step(0.01);
        }
        Pose pose = robot.getPose();
        System.out.println("turnTo(120): " + pose + " after " + robot.clock.seconds() + " s");
        assertFalse(follower.isBusy());
        assertEquals(120, Math.toDegrees(pose.heading), 2.5);
        assertEquals(10, pose.x, 0.75);
        assertEquals(10, pose.y, 0.75);
    }

    @Test
    public void blockedRobotGivesUpInsteadOfHanging() {
        SimulatedRobot robot = new SimulatedRobot();
        robot.blockX = 20;
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        follower.setStartingPose(Pose.ZERO);
        follower.followPath(new PathBuilder(Pose.ZERO).lineTo(new Pose(48, 0, 0)).build());
        while (follower.isBusy() && robot.clock.seconds() < 10) {
            follower.update();
            robot.step(0.01);
        }
        System.out.println("blocked at x=20: gave up after " + robot.clock.seconds() + " s");
        assertFalse(follower.isBusy());
        assertTrue(follower.wasStuck());
        assertTrue(robot.clock.seconds() < 4);
    }

    @Test
    public void looseEndToleranceFinishesSooner() {
        double strict = timeToFinish(Double.NaN);
        double loose = timeToFinish(3.0);
        System.out.println("finish time strict " + strict + " s, loose " + loose + " s");
        assertTrue(loose < strict);
    }

    private static double timeToFinish(double tolerance) {
        SimulatedRobot robot = new SimulatedRobot();
        Follower follower = new Follower(robot, robot, new FollowerConstants().brakingDeceleration(90), robot.clock);
        follower.setStartingPose(Pose.ZERO);
        PathBuilder builder = new PathBuilder(Pose.ZERO).lineTo(new Pose(40, 0, 0));
        if (!Double.isNaN(tolerance)) {
            builder.endTolerances(tolerance, Math.toRadians(10));
        }
        follower.followPath(builder.build());
        while (follower.isBusy() && robot.clock.seconds() < 6) {
            follower.update();
            robot.step(0.01);
        }
        return robot.clock.seconds();
    }

    @Test
    public void odometryArcMath() {
        Pose quarterCircle = Pose.ZERO;
        double radius = 20;
        for (int i = 0; i < 100; i++) {
            double turn = Math.PI / 2 / 100;
            quarterCircle = Odometry.integrate(quarterCircle, radius * turn, 0, turn);
        }
        assertEquals(radius, quarterCircle.x, 1e-6);
        assertEquals(radius, quarterCircle.y, 1e-6);
        assertEquals(Math.PI / 2, quarterCircle.heading, 1e-9);

        double[] spin = Odometry.threeWheelStep(-3.86 * 0.1, 2.44 * 0.1, -3.92 * 0.1, 3.86, -2.44, -3.92);
        assertEquals(0, spin[0], 1e-9);
        assertEquals(0, spin[1], 1e-9);
        assertEquals(0.1, spin[2], 1e-9);

        double[] strafe = Odometry.twoWheelStep(0, 5, 0, 3.86, -3.92);
        assertEquals(0, strafe[0], 1e-9);
        assertEquals(5, strafe[1], 1e-9);
    }

    @Test
    public void fieldTransformMapsDeviceToField() {
        FieldTransform transform = new FieldTransform();
        transform.align(new Pose(5, 5, 0.3), new Pose(100, 20, Math.PI / 2));
        Pose same = transform.toField(new Pose(5, 5, 0.3));
        assertEquals(100, same.x, EPS);
        assertEquals(20, same.y, EPS);
        assertEquals(Math.PI / 2, same.heading, EPS);
        Pose moved = transform.toField(new Pose(5 + 10 * Math.cos(0.3), 5 + 10 * Math.sin(0.3), 0.3));
        assertEquals(100, moved.x, EPS);
        assertEquals(30, moved.y, EPS);
    }

    @Test
    public void shotTableInterpolatesAndClamps() {
        ShotTable table = new ShotTable().add(48, 3400).add(24, 2800).add(72, 4000);
        assertEquals(2800, table.get(10), EPS);
        assertEquals(3100, table.get(36), EPS);
        assertEquals(3700, table.get(60), EPS);
        assertEquals(4000, table.get(100), EPS);
        assertTrue(Double.isNaN(new ShotTable().get(30)));
    }

    @Test
    public void shotSolverAimsFromTheTurret() {
        ShotSolver solver = new ShotSolver().shooterOffset(-1.28, 0).launchHeight(12).speed(24, 2800).speed(72, 4000);
        FieldTarget target = new FieldTarget(59.25, 55.52, 58.3);
        Pose robot = new Pose(59.25 + 1.28, 20, Math.PI / 2);
        robot = new Pose(59.25, 20 + 1.28, Math.PI / 2);
        ShotSolution shot = solver.solve(robot, target);
        assertEquals(35.52, shot.distance, 1e-6);
        assertEquals(Math.PI / 2, shot.fieldAngle, 1e-9);
        assertEquals(0, shot.robotRelativeAngle, 1e-9);
        assertEquals(46.3, shot.heightDifference, 1e-9);
        assertEquals(2800 + (35.52 - 24) / 48 * 1200, shot.flywheelSpeed, 1e-6);

        Pose sideways = new Pose(59.25, 20 + 1.28, 0);
        assertEquals(Math.PI / 2, solver.solve(sideways, target).robotRelativeAngle, 0.05);
    }

    @Test
    public void movingShotAimsBehindTheTarget() {
        ShotSolver solver = new ShotSolver().flightTime(0, 0.5).flightTime(100, 0.5);
        FieldTarget target = new FieldTarget(0, 50, 58);
        ShotSolution still = solver.solve(Pose.ZERO, Pose.ZERO, target);
        ShotSolution moving = solver.solve(Pose.ZERO, new Pose(20, 0, 0), target);
        assertEquals(0, still.aimPoint.x, EPS);
        assertEquals(-10, moving.aimPoint.x, EPS);
        assertTrue(moving.fieldAngle > still.fieldAngle);
    }

    @Test
    public void turretTakesTheShortLegalWay() {
        double limit = Math.PI;
        assertEquals(Math.toRadians(170), TurretMath.chooseAngle(Math.toRadians(170), 0, -limit, limit), EPS);
        assertEquals(Math.toRadians(-170), TurretMath.chooseAngle(Math.toRadians(190), 0, -limit, limit), EPS);
        double wide = Math.toRadians(270);
        assertEquals(Math.toRadians(190), TurretMath.chooseAngle(Math.toRadians(-170), Math.toRadians(180), -wide, wide), EPS);
        assertEquals(Math.toRadians(90), TurretMath.chooseAngle(Math.toRadians(170), 0, Math.toRadians(-90), Math.toRadians(90)), EPS);
    }

    @Test
    public void matchTimerAnnouncesOnce() {
        ManualClock clock = new ManualClock();
        MatchTimer timer = new MatchTimer(120, clock);
        timer.start();
        clock.advance(89);
        assertFalse(timer.justReached(30));
        clock.advance(2);
        assertTrue(timer.justReached(30));
        assertFalse(timer.justReached(30));
        assertEquals("0:29", timer.format());
    }

    @Test
    public void angleHelpersOnPoses() {
        Pose red = Pose.degrees(50, 20, 76);
        Pose blue = red.rotate180(144);
        assertEquals(94, blue.x, EPS);
        assertEquals(124, blue.y, EPS);
        assertEquals(MathUtil.normalizeAngle(Math.toRadians(256)), blue.heading, EPS);
        assertEquals(Math.PI / 4, Pose.ZERO.angleTo(new Vector2d(5, 5)), EPS);
    }
}
