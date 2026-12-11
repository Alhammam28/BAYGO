package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.Localizer;
import com.baymax.baygo.tuning.FollowerAutoTuner;

import org.junit.Test;

import java.util.Locale;

/** The follower auto-tune on the simulated robot: it must make bad gains clearly better and never run away. */
public class FollowerAutoTunerTest {
    private static final double DT = 0.01;
    private static final Pose START = new Pose(72, 72, 0);

    /** How well a set of gains drives: settle times and the straight run. */
    static final class Feel {
        double turnSettle;
        double turnOvershootDegrees;
        double stepSettle;
        double stepOvershoot;
        double runTime;
        double runOvershoot;
        double runError;

        @Override
        public String toString() {
            return String.format(Locale.US,
                    "turn settles %.2fs overshoot %.1fdeg | side step settles %.2fs overshoot %.2fin | 36in run %.2fs overshoot %.2fin end %.2fin",
                    turnSettle, turnOvershootDegrees, stepSettle, stepOvershoot, runTime, runOvershoot, runError);
        }
    }

    private static FollowerConstants constants(SimulatedRobot robot) {
        return new FollowerConstants()
                .maxVelocity(robot.topSpeed)
                .brakingDeceleration(FollowerSimulationTest.measureBraking(new SimulatedRobot()));
    }

    private static FollowerConstants badGains(SimulatedRobot robot) {
        return constants(robot)
                .headingPIDF(0.35, 0, 0, 0)
                .translationalPIDF(0.025, 0, 0, 0)
                .drivePIDF(0.004, 0, 0, 0);
    }

    /** Measures the gains on a fresh simulated robot (copies of the values, so nothing is shared). */
    static Feel feel(FollowerConstants gains) {
        Feel feel = new Feel();
        SimulatedRobot robot = new SimulatedRobot();
        FollowerConstants copy = constants(robot);
        copy.heading.set(gains.heading.p, gains.heading.i, gains.heading.d, gains.heading.f);
        copy.translational.set(gains.translational.p, gains.translational.i, gains.translational.d, gains.translational.f);
        copy.drive.set(gains.drive.p, gains.drive.i, gains.drive.d, gains.drive.f);
        Follower follower = new Follower(robot, robot, copy, robot.clock);
        follower.setStartingPose(START);

        // Turn 90 degrees: time until it stays within 2 degrees.
        follower.turnTo(Math.toRadians(90));
        double start = robot.clock.seconds();
        double lastOutside = 0;
        double maxPast = 0;
        while (robot.clock.seconds() - start < 4) {
            follower.update();
            robot.step(DT);
            double error = MathUtil.angleDifference(Math.toRadians(90), robot.getPose().heading);
            maxPast = Math.max(maxPast, -error);
            if (Math.abs(error) > Math.toRadians(2)) {
                lastOutside = robot.clock.seconds() - start;
            }
        }
        feel.turnSettle = lastOutside;
        feel.turnOvershootDegrees = Math.toDegrees(maxPast);

        // Side step of 8 inches: time until it stays within half an inch.
        Pose here = robot.getPose();
        Pose target = new Pose(here.x - 8, here.y, here.heading);   // robot faces +y now: its left is -x
        follower.holdPoint(target);
        start = robot.clock.seconds();
        lastOutside = 0;
        maxPast = 0;
        while (robot.clock.seconds() - start < 4) {
            follower.update();
            robot.step(DT);
            Pose pose = robot.getPose();
            maxPast = Math.max(maxPast, target.x - pose.x);
            if (pose.distanceTo(target) > 0.5) {
                lastOutside = robot.clock.seconds() - start;
            }
        }
        feel.stepSettle = lastOutside;
        feel.stepOvershoot = maxPast;

        // Straight run of 36 inches.
        here = robot.getPose();
        Pose end = new Pose(here.x, here.y + 36, here.heading);
        follower.followPath(follower.pathTo(end));
        start = robot.clock.seconds();
        maxPast = 0;
        while (follower.isBusy() && robot.clock.seconds() - start < 8) {
            follower.update();
            robot.step(DT);
            maxPast = Math.max(maxPast, robot.getPose().y - end.y);
        }
        feel.runTime = robot.clock.seconds() - start;
        feel.runError = robot.getPose().distanceTo(end);
        for (int i = 0; i < 50; i++) {
            follower.update();
            robot.step(DT);
            maxPast = Math.max(maxPast, robot.getPose().y - end.y);
        }
        feel.runOvershoot = maxPast;
        return feel;
    }

    private static final class Run {
        FollowerAutoTuner tuner;
        SimulatedRobot robot;
        FollowerConstants constants;
        double furthest;
        double seconds;
    }

    private static Run tune(FollowerConstants constants, SimulatedRobot robot, FollowerAutoTuner.Settings settings, double stopAfter) {
        Run run = new Run();
        run.robot = robot;
        run.constants = constants;
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        follower.setStartingPose(START);
        run.tuner = new FollowerAutoTuner(follower, settings);
        double begin = robot.clock.seconds();
        run.tuner.start(begin);
        while (run.tuner.isRunning() && robot.clock.seconds() - begin < stopAfter) {
            run.tuner.update(robot.clock.seconds());
            robot.step(DT);
            run.furthest = Math.max(run.furthest, robot.getPose().distanceTo(START));
        }
        run.seconds = robot.clock.seconds() - begin;
        return run;
    }

    @Test
    public void badGainsGetClearlyBetterStageByStage() {
        SimulatedRobot robot = new SimulatedRobot();
        FollowerConstants constants = badGains(robot);
        Feel before = feel(constants);
        Run run = tune(constants, robot, new FollowerAutoTuner.Settings(), 1800);
        Feel after = feel(constants);
        System.out.println("before: " + before);
        System.out.println("after:  " + after);
        System.out.println(String.format(Locale.US, "%.0f s simulated, furthest %.1f in", run.seconds, run.furthest));
        System.out.println(run.tuner.summary());
        System.out.println(run.tuner.getChanges());

        assertEquals(run.tuner.summary(), FollowerAutoTuner.Stage.DONE, run.tuner.getStage());
        assertEquals(5, run.tuner.getResults().size());
        for (FollowerAutoTuner.StageResult result : run.tuner.getResults()) {
            assertTrue(result.toString(), result.ok);
            if (!Double.isNaN(result.startCost)) {
                assertTrue(result.toString(), result.bestCost < 0.75 * result.startCost);
            }
        }
        // F: the simulated robot starts moving at about 0.088 power and turning at about 0.039.
        assertTrue("translational F " + constants.translational.f, constants.translational.f > 0.06 && constants.translational.f < 0.1);
        assertTrue("heading F " + constants.heading.f, constants.heading.f > 0.025 && constants.heading.f < 0.05);
        assertTrue(before + " / " + after, after.turnSettle < 0.7 * before.turnSettle);
        assertTrue(before + " / " + after, after.stepSettle < 0.7 * before.stepSettle);
        assertTrue(before + " / " + after, after.runTime < 0.8 * before.runTime);
        assertTrue(after.toString(), after.turnOvershootDegrees < 8);
        assertTrue(after.toString(), after.stepOvershoot < 1.0);
        assertTrue(after.toString(), after.runOvershoot < 1.5);
        assertTrue("stayed near its start: " + run.furthest, run.furthest < 36 + 12);
        assertTrue("fine PIDF setting is back", !constants.useFinePIDF);
        assertTrue(run.tuner.getChanges().containsKey("heading/p"));
        assertTrue(run.tuner.getChanges().containsKey("lockTranslational/p"));
    }

    @Test
    public void goodGainsNeverGetWorse() {
        SimulatedRobot robot = new SimulatedRobot();
        FollowerConstants constants = constants(robot);
        FollowerAutoTuner.Settings settings = new FollowerAutoTuner.Settings();
        settings.tuneFriction = false;
        settings.tuneLock = false;
        Run run = tune(constants, robot, settings, 1800);
        System.out.println(run.tuner.summary());
        assertEquals(FollowerAutoTuner.Stage.DONE, run.tuner.getStage());
        for (FollowerAutoTuner.StageResult result : run.tuner.getResults()) {
            assertTrue(result.toString(), result.bestCost <= result.startCost * 1.0001);
        }
    }

    @Test
    public void stoppingKeepsTheBestGainsAndStopsTheMotors() {
        SimulatedRobot robot = new SimulatedRobot();
        FollowerConstants constants = badGains(robot);
        FollowerAutoTuner.Settings settings = new FollowerAutoTuner.Settings();
        settings.tuneFriction = false;
        Run run = tune(constants, robot, settings, 40);
        assertTrue(run.tuner.isRunning());
        assertEquals(FollowerAutoTuner.Stage.HEADING, run.tuner.getStage());
        run.tuner.cancel();
        assertEquals(FollowerAutoTuner.Stage.FAILED, run.tuner.getStage());
        for (double power : robot.getWheelPowers()) {
            assertEquals(0, power, 1e-9);
        }
        FollowerAutoTuner.StageResult heading = run.tuner.getResults().get(0);
        assertEquals(FollowerAutoTuner.Stage.HEADING, heading.stage);
        assertTrue(heading.toString(), heading.bestCost <= heading.startCost);
        assertEquals(run.tuner.getChanges().get("heading/p"), constants.heading.p, 1e-9);
        assertTrue(run.tuner.getMessage().contains("stopped"));
    }

    @Test
    public void lostOdometryStopsEverything() {
        final SimulatedRobot robot = new SimulatedRobot();
        FollowerConstants constants = badGains(robot);
        Localizer broken = new Localizer() {
            @Override
            public void update() {
                robot.update();
            }

            @Override
            public Pose getPose() {
                return robot.clock.seconds() > 5 ? new Pose(Double.NaN, Double.NaN, 0) : robot.getPose();
            }

            @Override
            public void setPose(Pose pose) {
                robot.setPose(pose);
            }

            @Override
            public Pose getVelocity() {
                return robot.getVelocity();
            }
        };
        Follower follower = new Follower(broken, robot, constants, robot.clock);
        follower.setStartingPose(START);
        FollowerAutoTuner tuner = new FollowerAutoTuner(follower, new FollowerAutoTuner.Settings());
        tuner.start(robot.clock.seconds());
        while (tuner.isRunning() && robot.clock.seconds() < 60) {
            tuner.update(robot.clock.seconds());
            robot.step(DT);
        }
        assertEquals(FollowerAutoTuner.Stage.FAILED, tuner.getStage());
        assertTrue(tuner.getMessage(), tuner.getMessage().contains("odometry"));
        for (double power : robot.getWheelPowers()) {
            assertEquals(0, power, 1e-9);
        }
        assertFalse(tuner.isRunning());
    }

    @Test
    public void onlyTheChosenStagesRun() {
        SimulatedRobot robot = new SimulatedRobot();
        FollowerConstants constants = badGains(robot);
        FollowerAutoTuner.Settings settings = new FollowerAutoTuner.Settings();
        settings.tuneFriction = false;
        settings.tuneHeading = false;
        settings.tuneDrive = false;
        settings.tuneLock = false;
        double headingP = constants.heading.p;
        Run run = tune(constants, robot, settings, 900);
        assertEquals(FollowerAutoTuner.Stage.DONE, run.tuner.getStage());
        assertEquals(1, run.tuner.getResults().size());
        assertEquals(FollowerAutoTuner.Stage.TRANSLATIONAL, run.tuner.getResults().get(0).stage);
        assertEquals(headingP, constants.heading.p, 1e-12);
        assertFalse(run.tuner.getChanges().containsKey("heading/p"));
        assertTrue(new Vector2d(1, 0).norm() > 0);
    }
}
