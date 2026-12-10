package com.baymax.baygo;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.drive.Drivetrain;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.Localizer;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;

import org.junit.Test;

import java.util.Random;

/**
 * Things that break other path libraries: update() called twice a loop, odd loop times, zero-length
 * paths, heading wrap-around, a localizer returning garbage (ESD). None may produce NaN powers or
 * leave the follower busy forever.
 */
public class RobustnessTest {
    private static final double DT = 0.02;

    /** A simulated robot whose localizer can be made to return garbage, and that records every power sent. */
    private static final class Rig implements Localizer, Drivetrain {
        final SimulatedMecanum robot = new SimulatedMecanum();
        final FollowerConstants constants = new FollowerConstants();
        final Follower follower;
        boolean garbage;
        Vector2d offset = Vector2d.ZERO;
        boolean sawNaNPower;
        double maxPower;

        Rig(Pose start) {
            SimModel.DEFAULT.applyTo(robot, constants);
            follower = new Follower(this, this, constants, robot.clock);
            follower.setStartingPose(start);
        }

        @Override
        public void update() {
            robot.update();
        }

        @Override
        public Pose getPose() {
            return garbage ? new Pose(Double.NaN, 1e30, Double.POSITIVE_INFINITY) : robot.getPose().plus(offset);
        }

        @Override
        public void setPose(Pose pose) {
            robot.setPose(pose);
        }

        @Override
        public Pose getVelocity() {
            return garbage ? new Pose(Double.NaN, Double.NaN, Double.NaN) : robot.getVelocity();
        }

        @Override
        public void runFollower(Vector2d correction, Vector2d drive, double turn, double power) {
            check(correction.x, correction.y, drive.x, drive.y, turn);
            robot.runFollower(correction, drive, turn, power);
        }

        @Override
        public void runTeleOp(Vector2d translation, double turn, double power) {
            check(translation.x, translation.y, turn);
            robot.runTeleOp(translation, turn, power);
        }

        @Override
        public void stop() {
            robot.stop();
        }

        private void check(double... values) {
            for (double value : values) {
                if (Double.isNaN(value) || Double.isInfinite(value)) {
                    sawNaNPower = true;
                }
            }
            for (double wheel : robot.getWheelPowers()) {
                maxPower = Math.max(maxPower, Math.abs(wheel));
            }
        }

        /** Runs until the follower is no longer busy; returns seconds, or -1 when it never finished. */
        double runUntilDone(double maxSeconds, int updatesPerLoop) {
            double t = 0;
            while (t < maxSeconds) {
                for (int i = 0; i < updatesPerLoop; i++) {
                    follower.update();
                }
                robot.step(DT);
                t += DT;
                if (!follower.isBusy()) {
                    return t;
                }
            }
            return -1;
        }
    }

    private static void assertPoseFinite(Pose pose) {
        assertTrue("finite pose " + pose, Double.isFinite(pose.x) && Double.isFinite(pose.y) && Double.isFinite(pose.heading));
    }

    @Test
    public void updateCalledTwiceAPerLoopStaysStable() {
        // Pedro Pathing users break their robot by calling follower.update() twice per loop.
        Rig once = new Rig(Pose.degrees(10, 10, 0));
        once.follower.followPath(new PathBuilder(once.follower.getPose()).lineTo(Pose.degrees(50, 30, 90)).build());
        double onceTime = once.runUntilDone(6, 1);
        Rig twice = new Rig(Pose.degrees(10, 10, 0));
        twice.follower.followPath(new PathBuilder(twice.follower.getPose()).lineTo(Pose.degrees(50, 30, 90)).build());
        double twiceTime = twice.runUntilDone(6, 2);
        Pose end = twice.robot.getPose();
        System.out.printf("update() once per loop: %.2f s, twice per loop: %.2f s, end %s%n", onceTime, twiceTime, end);
        assertTrue("finishes with double updates", twiceTime > 0);
        assertTrue("same quality: " + end, end.distanceTo(Pose.degrees(50, 30, 90)) < 1.5);
        assertFalse(twice.sawNaNPower);
    }

    @Test
    public void zeroLengthAndTinyPathsFinish() {
        Rig rig = new Rig(Pose.degrees(30, 30, 0));
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(30, 30, 0)).build());
        double zero = rig.runUntilDone(4, 1);
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(30.1, 30, 0)).build());
        double tiny = rig.runUntilDone(4, 1);
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(30, 30, 180)).build());
        double turnOnly = rig.runUntilDone(5, 1);
        System.out.printf("zero-length path %.2f s, 0.1 in path %.2f s, turn-only path %.2f s, end %s%n",
                zero, tiny, turnOnly, rig.robot.getPose());
        assertTrue("zero-length path finishes", zero > 0);
        assertTrue("tiny path finishes", tiny > 0);
        assertTrue("turn-only path finishes", turnOnly > 0);
        assertFalse(rig.sawNaNPower);
        assertPoseFinite(rig.robot.getPose());
        assertTrue(Math.abs(MathUtil.angleDifference(Math.PI, rig.robot.getPose().heading)) < Math.toRadians(4));
    }

    @Test
    public void headingWrapsTheShortWay() {
        Rig rig = new Rig(Pose.degrees(30, 30, 170));
        rig.follower.turnToDegrees(-170);
        double maxTurned = 0;
        for (int i = 0; i < 150; i++) {
            rig.follower.update();
            rig.robot.step(DT);
            maxTurned = Math.max(maxTurned, Math.abs(MathUtil.angleDifference(rig.robot.getPose().heading, Math.toRadians(170))));
        }
        System.out.printf("170 -> -170 deg: turned at most %.1f deg%n", Math.toDegrees(maxTurned));
        assertTrue("turns 20 degrees, not 340", maxTurned < Math.toRadians(40));
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(50, 30, 175)).build());
        assertTrue(rig.runUntilDone(5, 1) > 0);
    }

    @Test
    public void jitteryLoopTimesStillFinish() {
        Random random = new Random(7);
        Rig rig = new Rig(Pose.degrees(10, 10, 0));
        PathChain chain = new PathBuilder(rig.follower.getPose())
                .curveTo(new Pose(40, 10), Pose.degrees(40, 40, 90))
                .lineTo(Pose.degrees(10, 60, 180))
                .build();
        rig.follower.followPath(chain);
        double t = 0;
        while (rig.follower.isBusy() && t < 12) {
            double dt = 0.005 + random.nextDouble() * 0.07;
            rig.follower.update();
            rig.robot.step(dt);
            t += dt;
        }
        System.out.printf("random 5-75 ms loops: done after %.2f s at %s%n", t, rig.robot.getPose());
        assertFalse("finished", rig.follower.isBusy());
        assertTrue(rig.robot.getPose().distanceTo(Pose.degrees(10, 60, 180)) < 2);
        assertFalse(rig.sawNaNPower);
    }

    @Test
    public void garbageFromTheLocalizerIsIgnored() {
        // ESD can make odometry return NaN or huge numbers for a moment.
        Rig rig = new Rig(Pose.degrees(10, 10, 0));
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(50, 10, 0)).build());
        for (int i = 0; i < 25; i++) {
            rig.follower.update();
            rig.robot.step(DT);
        }
        rig.garbage = true;
        for (int i = 0; i < 5; i++) {
            rig.follower.update();
            rig.robot.step(DT);
            assertPoseFinite(rig.follower.getPose());
        }
        rig.garbage = false;
        double done = rig.runUntilDone(6, 1);
        System.out.printf("NaN/huge localizer readings for 5 loops: finished after %.2f s more at %s, %d bad readings%n",
                done, rig.robot.getPose(), rig.follower.getBadPoseCount());
        assertFalse("no NaN sent to the motors", rig.sawNaNPower);
        assertTrue(done > 0);
        assertTrue(rig.robot.getPose().distanceTo(Pose.degrees(50, 10, 0)) < 1.5);
        assertTrue(rig.follower.getBadPoseCount() >= 5);
    }

    @Test
    public void localizerStuckOnGarbageStopsTheMotors() {
        Rig rig = new Rig(Pose.degrees(10, 10, 0));
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(100, 10, 0)).build());
        for (int i = 0; i < 25; i++) {
            rig.follower.update();
            rig.robot.step(DT);
        }
        rig.garbage = true;
        for (int i = 0; i < 40; i++) {
            rig.follower.update();
            rig.robot.step(DT);
        }
        double[] wheels = rig.robot.getWheelPowers();
        double largest = 0;
        for (double wheel : wheels) {
            largest = Math.max(largest, Math.abs(wheel));
        }
        System.out.printf("odometry dead for 0.8 s: wheel powers %.2f, follower %s%n", largest, rig.follower.getMode());
        assertTrue("motors off while the position is unknown", largest < 1e-9);
        assertFalse(rig.sawNaNPower);
    }

    @Test
    public void oneLoopJumpIsIgnoredButARealResetIsAccepted() {
        Rig rig = new Rig(Pose.degrees(10, 10, 0));
        rig.follower.followPath(new PathBuilder(rig.follower.getPose()).lineTo(Pose.degrees(50, 10, 0)).build());
        for (int i = 0; i < 25; i++) {
            rig.follower.update();
            rig.robot.step(DT);
        }
        Pose before = rig.follower.getPose();
        rig.offset = new Vector2d(30, -20);   // one glitched reading, believable numbers
        rig.follower.update();
        rig.robot.step(DT);
        assertTrue("glitch ignored", rig.follower.getPose().distanceTo(before) < 3);
        rig.offset = Vector2d.ZERO;
        assertTrue(rig.runUntilDone(6, 1) > 0);
        assertTrue(rig.robot.getPose().distanceTo(Pose.degrees(50, 10, 0)) < 1.5);
        assertTrue(rig.follower.getRejectedJumpCount() >= 1);
        // A lasting change (the localizer was reset) is accepted after a few readings.
        rig.offset = new Vector2d(20, 0);
        for (int i = 0; i < 4; i++) {
            rig.follower.update();
            rig.robot.step(DT);
        }
        System.out.printf("jump filter: %d glitches thrown away, lasting 20 in reset seen as %s%n",
                rig.follower.getRejectedJumpCount(), rig.follower.getPose());
        assertTrue("reset accepted", Math.abs(rig.follower.getPose().x - (rig.robot.getPose().x + 20)) < 1);
    }

    @Test
    public void startPoseNeverSetIsReported() {
        SimulatedMecanum robot = new SimulatedMecanum();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        assertFalse(follower.isStartingPoseSet());
        follower.setStartingPose(Pose.degrees(9, 9, 0));
        assertTrue(follower.isStartingPoseSet());
    }
}
