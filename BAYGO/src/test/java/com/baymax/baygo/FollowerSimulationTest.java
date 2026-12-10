package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.Curve;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;

import org.junit.Before;
import org.junit.Test;

/** Drives a simulated robot with the real follower code and checks the results. */
public class FollowerSimulationTest {
    private static final double DT = 0.01;

    private SimulatedRobot robot;
    private Follower follower;

    static final class Run {
        boolean finished;
        double time;
        double maxPathError;
        double maxX = Double.NEGATIVE_INFINITY;
        Pose end;

        @Override
        public String toString() {
            return String.format(java.util.Locale.US, "finished=%s time=%.2fs maxPathError=%.2fin maxX=%.2f end=%s",
                    finished, time, maxPathError, maxX, end);
        }
    }

    @Before
    public void setUp() {
        robot = new SimulatedRobot();
        FollowerConstants constants = new FollowerConstants()
                .maxVelocity(robot.topSpeed)
                .brakingDeceleration(measureBraking(new SimulatedRobot()));
        follower = new Follower(robot, robot, constants, robot.clock);
        follower.setStartingPose(Pose.ZERO);
    }

    /** Same procedure as the braking tuner: full speed, cut the power, measure the stopping distance. */
    static double measureBraking(SimulatedRobot sim) {
        sim.runTeleOp(new Vector2d(1, 0), 0, 1);
        for (int i = 0; i < 200; i++) {
            sim.step(DT);
            sim.update();
        }
        double speed = sim.getVelocity().x;
        double startX = sim.getPose().x;
        sim.stop();
        for (int i = 0; i < 300; i++) {
            sim.step(DT);
            sim.update();
        }
        double distance = sim.getPose().x - startX;
        return speed * speed / (2 * distance);
    }

    private Run follow(PathChain chain, double timeout, double dt) {
        follower.followPath(chain);
        Run run = new Run();
        double start = robot.clock.seconds();
        while (follower.isBusy() && robot.clock.seconds() - start < timeout) {
            follower.update();
            robot.step(dt);
            Pose pose = robot.getPose();
            run.maxPathError = Math.max(run.maxPathError, distanceToChain(chain, pose));
            run.maxX = Math.max(run.maxX, pose.x);
        }
        run.finished = !follower.isBusy();
        run.time = robot.clock.seconds() - start;
        run.end = robot.getPose();
        return run;
    }

    private void simulate(double seconds, double dt) {
        double end = robot.clock.seconds() + seconds;
        while (robot.clock.seconds() < end) {
            follower.update();
            robot.step(dt);
        }
    }

    private static double distanceToChain(PathChain chain, Pose pose) {
        double best = Double.MAX_VALUE;
        for (int i = 0; i < chain.size(); i++) {
            Curve curve = chain.getPath(i).getCurve();
            double t = curve.closestT(pose.position(), Double.NaN);
            best = Math.min(best, curve.point(t).distanceTo(pose.position()));
        }
        return best;
    }

    private static void assertArrived(Run run, Pose target, double positionTolerance, double headingToleranceDegrees) {
        assertTrue("did not finish: " + run, run.finished);
        assertEquals("x " + run, target.x, run.end.x, positionTolerance);
        assertEquals("y " + run, target.y, run.end.y, positionTolerance);
        double headingError = Math.toDegrees(Math.abs(
                com.baymax.baygo.geometry.MathUtil.angleDifference(target.heading, run.end.heading)));
        assertTrue("heading off by " + headingError + " deg: " + run, headingError < headingToleranceDegrees);
    }

    @Test
    public void straightLine() {
        Pose target = new Pose(48, 0, 0);
        Run run = follow(new PathBuilder(Pose.ZERO).lineTo(target).build(), 5, DT);
        System.out.println("straightLine: " + run);
        assertArrived(run, target, 1.0, 2);
        assertTrue("left the line: " + run, run.maxPathError < 0.5);
        assertTrue("too slow: " + run, run.time < 2.5);
    }

    @Test
    public void curveWithTangentHeading() {
        Pose target = Pose.degrees(40, 40, 90);
        PathChain chain = new PathBuilder(Pose.ZERO).curveTo(new Pose(40, 0), target).tangentHeading().build();
        Run run = follow(chain, 6, DT);
        System.out.println("curveWithTangentHeading: " + run);
        assertArrived(run, target, 1.0, 2);
        assertTrue("left the curve: " + run, run.maxPathError < 2.0);
    }

    @Test
    public void sCurveWhileTurning() {
        Pose target = Pose.degrees(60, 30, 180);
        PathChain chain = new PathBuilder(Pose.ZERO).curveTo(new Pose(35, 0), new Pose(25, 30), target).build();
        Run run = follow(chain, 6, DT);
        System.out.println("sCurveWhileTurning: " + run);
        assertArrived(run, target, 1.0, 2);
        assertTrue("left the curve: " + run, run.maxPathError < 2.5);
    }

    @Test
    public void sharpCornerDoesNotOvershoot() {
        Pose corner = new Pose(30, 0, 0);
        Pose target = new Pose(30, 30, 0);
        PathChain chain = new PathBuilder(Pose.ZERO).lineTo(corner).lineTo(target).build();
        Run run = follow(chain, 6, DT);
        System.out.println("sharpCornerDoesNotOvershoot: " + run);
        assertArrived(run, target, 1.0, 2);
        assertTrue("overshot the corner: " + run, run.maxX < corner.x + 1.5);
    }

    @Test
    public void turnsWhileDriving() {
        Pose target = Pose.degrees(40, 20, 90);
        Run run = follow(new PathBuilder(Pose.ZERO).lineTo(target).build(), 5, DT);
        System.out.println("turnsWhileDriving: " + run);
        assertArrived(run, target, 1.0, 2);
    }

    @Test
    public void slowLoopStillWorks() {
        Pose target = Pose.degrees(40, 40, 90);
        PathChain chain = new PathBuilder(Pose.ZERO).curveTo(new Pose(40, 0), target).tangentHeading().build();
        Run run = follow(chain, 6, 0.025);
        System.out.println("slowLoopStillWorks (40 Hz): " + run);
        assertArrived(run, target, 1.0, 2.5);
        assertTrue("left the curve: " + run, run.maxPathError < 2.5);
    }

    @Test
    public void holdsPointAgainstPush() {
        follower.holdPoint(Pose.ZERO);
        simulate(0.5, DT);
        robot.push(4, -3, Math.toRadians(20));
        simulate(2.5, DT);
        Pose pose = robot.getPose();
        System.out.println("holdsPointAgainstPush: " + pose);
        assertEquals(0, pose.x, 0.75);
        assertEquals(0, pose.y, 0.75);
        assertEquals(0, pose.heading, Math.toRadians(2));
    }

    @Test
    public void callbacksRunExactlyOnce() {
        int[] counts = new int[3];
        PathChain chain = new PathBuilder(Pose.ZERO)
                .lineTo(new Pose(36, 0, 0))
                .atT(0.5, () -> counts[0]++)
                .afterSeconds(0.3, () -> counts[1]++)
                .whenNear(new Pose(36, 0), 6, () -> counts[2]++)
                .build();
        Run run = follow(chain, 5, DT);
        simulate(0.5, DT);
        assertTrue(run.finished);
        assertEquals(1, counts[0]);
        assertEquals(1, counts[1]);
        assertEquals(1, counts[2]);
    }

    @Test
    public void fieldCentricTeleOpDrivesAlongTheField() {
        follower.setStartingPose(Pose.degrees(0, 0, 90));
        follower.startTeleOpDrive();
        follower.setTeleOpDrive(1, 0, 0, false);
        simulate(0.5, DT);
        Pose pose = robot.getPose();
        System.out.println("fieldCentricTeleOp: " + pose);
        assertTrue("should drive along +x: " + pose, pose.x > 10);
        assertEquals(0, pose.y, 1.5);
    }

    @Test
    public void headingHoldResistsBumps() {
        follower.startTeleOpDrive();
        follower.setHeadingHold(true);
        follower.setTeleOpDrive(0, 0.8, 0, true);
        simulate(0.5, DT);
        robot.push(0, 0, Math.toRadians(15));
        simulate(1.0, DT);
        Pose pose = robot.getPose();
        System.out.println("headingHoldResistsBumps: " + pose);
        assertEquals(0, pose.heading, Math.toRadians(2));
    }

    @Test
    public void reachesTheEndEvenWithWeakerMotors() {
        robot.topSpeed = 45;
        robot.responseTime = 0.5;
        Pose target = Pose.degrees(40, 40, 90);
        PathChain chain = new PathBuilder(Pose.ZERO).curveTo(new Pose(40, 0), target).tangentHeading().build();
        Run run = follow(chain, 8, DT);
        System.out.println("weakerMotors (untuned constants): " + run);
        assertArrived(run, target, 1.0, 2.5);
    }
}
