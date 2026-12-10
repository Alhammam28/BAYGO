package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.TuningRegistry;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.robot.DriverCommand;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.robot.SpotLock;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.teleop.ButtonEdges;
import com.baymax.baygo.teleop.GamepadButton;
import com.baymax.baygo.tuning.LockAutoTuner;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.util.List;
import java.util.Properties;

/** Teaching spot buttons on the field, the lock auto-tune and the pre-match checks. */
public class TeachAndTuneTest {
    private static final double DT = 0.02;

    private static final class Rig {
        final SimulatedMecanum robot = new SimulatedMecanum();
        final FollowerConstants constants = new FollowerConstants();
        final DriverControls controls = new DriverControls();
        final Follower follower;
        final BaygoRobot baygo;

        Rig(Alliance alliance, Pose start) {
            SimModel.DEFAULT.applyTo(robot, constants);
            robot.strafeMultiplier = 1.25;
            follower = new Follower(robot, robot, constants, robot.clock);
            baygo = new BaygoRobot(follower, alliance, new ShotSolver(), controls);
            baygo.setStartingPose(start);
            baygo.startTeleOp();
        }

        DriverCommand loop(DriverCommand command) {
            baygo.update();
            baygo.drive(command);
            robot.step(DT);
            return command;
        }

        void run(double seconds, double forward, double left, double turn) {
            for (double t = 0; t < seconds; t += DT) {
                DriverCommand command = new DriverCommand();
                command.forward = forward;
                command.left = left;
                command.turn = turn;
                loop(command);
            }
        }

        /** Holds the teach button and presses {@code button} (both on gamepad1). */
        DriverCommand teachWith(GamepadButton button) {
            ButtonEdges edges = new ButtonEdges();
            double[] pad1 = new double[17];
            double[] pad2 = new double[17];
            pad1[controls.lock.teachButton.standardIndex()] = 1;
            edges.update(pad1, pad2);
            pad1[button.standardIndex()] = 1;
            edges.update(pad1, pad2);
            return loop(baygo.readButtons(edges, new DriverCommand()));
        }
    }

    private static double headingDegrees(Pose a, Pose b) {
        return Math.abs(Math.toDegrees(MathUtil.angleDifference(a.heading, b.heading)));
    }

    @Test
    public void teachButtonPlusSpotButtonSavesThatSpot() throws Exception {
        Rig rig = new Rig(Alliance.RED, Pose.degrees(30, 30, 0));
        TuningRegistry registry = BaygoDashboard.tuning();
        File storage = File.createTempFile("baygo-teach", ".properties");
        assertTrue(storage.delete());
        registry.addObject("Controls", "test", rig.controls);
        registry.setStorage(storage);
        try {
            registry.set("Controls/turnSpeed", "0.5");          // an edit the drivers did not save
            rig.run(0.7, 1, 0.4, 0.5);
            rig.run(1.0, 0, 0, 0);
            Pose here = rig.baygo.getPose();

            DriverCommand command = rig.teachWith(GamepadButton.B);   // LB + B: spot 2
            assertEquals(1, command.teachSpot);
            assertEquals("teaching does not drive anywhere", -1, command.spot);
            assertEquals("rumbles to confirm", 1, command.lockRumble);
            assertFalse(rig.baygo.getSpotLock().isActive());
            SpotLock.Slot slot = rig.controls.lock.slot2;
            assertEquals(SpotLock.Spot.FIXED, slot.spot);
            assertEquals(here.x, slot.x, 0.06);
            assertEquals(here.y, slot.y, 0.06);
            assertEquals(Math.toDegrees(here.heading), Math.toDegrees(slot.heading), 0.3);
            System.out.printf("Taught spot 2 at %s -> x %.1f y %.1f heading %.1f%n", here, slot.x, slot.y,
                    Math.toDegrees(slot.heading));

            Properties saved = new Properties();
            try (InputStream input = new FileInputStream(storage)) {
                saved.load(input);
            }
            assertEquals("FIXED", saved.getProperty("Controls/lock/slot2/spot"));
            assertNotNull(saved.getProperty("Controls/lock/slot2/x"));
            assertNull("other edits stay unsaved", saved.getProperty("Controls/turnSpeed"));

            // Drive away: B alone now goes back to the taught spot and locks.
            rig.run(0.8, 0, 1, 0.6);
            rig.run(0.5, 0, 0, 0);
            assertTrue(rig.baygo.getPose().distanceTo(here) > 12);
            DriverCommand press = new DriverCommand();
            press.spot = 1;
            rig.loop(press);
            for (double t = 0; t < 5 && !rig.baygo.isLockedOnSpot(); t += DT) {
                rig.run(DT, 0, 0, 0);
            }
            rig.run(0.8, 0, 0, 0);
            Pose back = rig.baygo.getPose();
            assertTrue("back on the taught spot: " + back, back.distanceTo(here) < 0.6);
            assertTrue("same heading: " + back, headingDegrees(back, here) < 2);
        } finally {
            registry.setStorage(null);
            assertTrue(!storage.exists() || storage.delete());
        }
    }

    @Test
    public void blueTeachesInRedCoordinates() {
        Rig rig = new Rig(Alliance.BLUE, Pose.degrees(100, 110, -90));
        rig.run(0.3, 0, 0, 0);
        Pose here = rig.baygo.getPose();
        rig.controls.lock.slot4.enabled = true;
        rig.teachWith(GamepadButton.LEFT_STICK_BUTTON);           // LB + L3: spot 4
        SpotLock.Slot slot = rig.controls.lock.slot4;
        assertEquals(144 - here.x, slot.x, 0.06);
        assertEquals(144 - here.y, slot.y, 0.06);
        assertTrue("stored for RED", Math.abs(Math.toDegrees(slot.heading) - 90) < 1);
        Pose spot = rig.baygo.spotPose(slot);
        assertTrue("and goes back to the same place on BLUE", spot.distanceTo(here) < 0.1);
    }

    @Test
    public void lockAutoTuneFindsStifferGainsThatHoldAPushedRobot() {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants measuredOn = new FollowerConstants();
        SimModel.DEFAULT.applyTo(robot, measuredOn);
        robot.strafeMultiplier = 1.25;
        robot.setPose(Pose.degrees(40, 40, 30));
        LockAutoTuner tuner = new LockAutoTuner(robot, robot);
        tuner.start(robot.clock.seconds());
        double seconds = 0;
        double furthest = 0;
        LockAutoTuner.Phase phase = tuner.getPhase();
        while (phase != LockAutoTuner.Phase.DONE && phase != LockAutoTuner.Phase.FAILED && seconds < 30) {
            phase = tuner.update(robot.clock.seconds());
            robot.step(DT);
            seconds += DT;
            furthest = Math.max(furthest, robot.getPose().distanceTo(Pose.degrees(40, 40, 30)));
        }
        System.out.printf("Lock auto-tune: %s after %.1f s, moved at most %.1f in: %s%n", phase, seconds, furthest,
                tuner.getMessage());
        assertEquals(LockAutoTuner.Phase.DONE, phase);
        assertTrue("quick: " + seconds, seconds < 15);
        assertTrue("stays near where it started: " + furthest, furthest < 4);
        assertEquals("motors off at the end", 0, maxPower(robot), 1e-9);
        double[] drive = tuner.translationalGains();
        double[] turn = tuner.headingGains();
        for (double gain : new double[] {drive[0], drive[1], drive[2], turn[0], turn[1], turn[2]}) {
            assertTrue("positive and finite: " + gain, gain > 0 && Double.isFinite(gain));
        }

        double tuned = pushedError(drive, turn);
        FollowerConstants defaults = new FollowerConstants();
        double[] startDrive = {defaults.lockTranslational.p, defaults.lockTranslational.i, defaults.lockTranslational.d};
        double[] startTurn = {defaults.lockHeading.p, defaults.lockHeading.i, defaults.lockHeading.d};
        double untuned = pushedError(startDrive, startTurn);
        System.out.printf("Shoved at 30%% power: starting gains drift %.2f in, tuned %.2f in%n", untuned, tuned);
        assertTrue("tuned gains hold the spot better: " + tuned + " vs " + untuned, tuned < untuned / 2);
        assertTrue(tuned < 0.5);
    }

    /** Worst distance from the spot while another robot pushes at 30 % power, with these lock gains. */
    private static double pushedError(double[] drive, double[] turn) {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants constants = new FollowerConstants();
        SimModel.DEFAULT.applyTo(robot, constants);
        robot.strafeMultiplier = 1.25;
        constants.lockTranslationalPIDF(drive[0], drive[1], drive[2], constants.lockTranslational.f);
        constants.lockHeadingPIDF(turn[0], turn[1], turn[2], constants.lockHeading.f);
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        Pose spot = Pose.degrees(30, 30, 0);
        follower.setStartingPose(spot);
        follower.lock(spot);
        for (double t = 0; t < 0.5; t += DT) {
            follower.update();
            robot.step(DT);
        }
        robot.externalPush = new Vector2d(0.3, 0.1);
        robot.externalTurn = 0.1;
        double worst = 0;
        for (double t = 0; t < 3; t += DT) {
            follower.update();
            robot.step(DT);
            worst = Math.max(worst, robot.getPose().distanceTo(spot));
        }
        return worst;
    }

    private static double maxPower(SimulatedMecanum robot) {
        double max = 0;
        for (double power : robot.getWheelPowers()) {
            max = Math.max(max, Math.abs(power));
        }
        return max;
    }

    @Test
    public void lockAutoTuneStopsWhenTheRobotGoesTooFarOrIsCancelled() {
        SimulatedMecanum robot = new SimulatedMecanum();
        robot.setPose(Pose.degrees(40, 40, 0));
        LockAutoTuner tuner = new LockAutoTuner(robot, robot);
        tuner.maxTravel = 3;
        tuner.start(robot.clock.seconds());
        robot.externalPush = new Vector2d(0.6, 0);            // someone leans on it during the test
        LockAutoTuner.Phase phase = tuner.getPhase();
        for (int i = 0; i < 500 && phase != LockAutoTuner.Phase.FAILED && phase != LockAutoTuner.Phase.DONE; i++) {
            phase = tuner.update(robot.clock.seconds());
            robot.step(DT);
        }
        assertEquals(LockAutoTuner.Phase.FAILED, phase);
        assertTrue(tuner.getMessage(), tuner.getMessage().contains("lower the relay power"));
        assertEquals(0, maxPower(robot), 1e-9);

        robot.externalPush = Vector2d.ZERO;
        LockAutoTuner second = new LockAutoTuner(robot, robot);
        second.start(robot.clock.seconds());
        for (int i = 0; i < 20; i++) {
            second.update(robot.clock.seconds());
            robot.step(DT);
        }
        assertTrue(maxPower(robot) > 0);
        second.cancel();
        assertEquals(LockAutoTuner.Phase.FAILED, second.getPhase());
        assertEquals("stopped", second.getMessage());
        assertEquals(0, maxPower(robot), 1e-9);
    }

    @Test
    public void preMatchChecksListWhatIsWrong() {
        SimulatedMecanum robot = new SimulatedMecanum();
        DriverControls controls = new DriverControls();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        BaygoRobot baygo = new BaygoRobot(follower, Alliance.RED, new ShotSolver(), controls);
        List<String> problems = baygo.preMatchProblems();
        assertEquals(1, problems.size());
        assertTrue(problems.get(0), problems.get(0).contains("setStartingPose"));

        baygo.setStartingPose(Pose.degrees(30, 30, 0));
        assertTrue(baygo.preMatchProblems().toString(), baygo.preMatchProblems().isEmpty());

        controls.spotButton(2, 1, GamepadButton.X, SpotLock.Spot.PARK);   // X is also "HIVE tipped"
        problems = baygo.preMatchProblems();
        System.out.println("Pre-match problems: " + problems);
        assertEquals(1, problems.size());
        assertTrue(problems.get(0), problems.get(0).startsWith("Button clash: gamepad1 X"));
    }
}
