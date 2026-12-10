package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.robot.DriverCommand;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.robot.SpotLock;
import com.baymax.baygo.season.biobuzz.Hive;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.PracticeSession;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.teleop.ButtonEdges;
import com.baymax.baygo.teleop.GamepadButton;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

import java.util.List;

/** TeleOp spot buttons: drive to a spot by itself, lock there like a rock, press again to release. */
public class SpotLockTest {
    private static final double DT = 0.02;

    /** A simulated R2 with the real BaygoRobot TeleOp driving. */
    private static final class Rig {
        final SimulatedMecanum robot = new SimulatedMecanum();
        final FollowerConstants constants = new FollowerConstants();
        final DriverControls controls = new DriverControls();
        final Follower follower;
        final BaygoRobot baygo;
        double peakSpeed;

        Rig(Pose start) {
            SimModel.DEFAULT.applyTo(robot, constants);
            robot.strafeMultiplier = 1.25;
            follower = new Follower(robot, robot, constants, robot.clock);
            baygo = new BaygoRobot(follower, Alliance.RED, new ShotSolver(), controls);
            baygo.setStartingPose(start);
            baygo.startTeleOp();
        }

        /** One loop: sticks (forward, left, turn) and maybe a spot button (-1: none). */
        DriverCommand loop(double forward, double left, double turn, int spot) {
            DriverCommand command = new DriverCommand();
            command.forward = forward;
            command.left = left;
            command.turn = turn;
            command.spot = spot;
            baygo.update();
            baygo.drive(command);
            robot.step(DT);
            Pose velocity = robot.getVelocity();
            peakSpeed = Math.max(peakSpeed, Math.hypot(velocity.x, velocity.y));
            return command;
        }

        void run(double seconds, double forward, double left, double turn) {
            for (double t = 0; t < seconds; t += DT) {
                loop(forward, left, turn, -1);
            }
        }

        /** Runs until the spot locks (or the time is up); returns the seconds it took. */
        double runUntilLocked(double maxSeconds) {
            double t = 0;
            while (t < maxSeconds && !baygo.isLockedOnSpot()) {
                loop(0, 0, 0, -1);
                t += DT;
            }
            return t;
        }

        double speed() {
            Pose velocity = robot.getVelocity();
            return Math.hypot(velocity.x, velocity.y);
        }
    }

    private static double headingErrorDegrees(Pose a, Pose b) {
        return Math.abs(Math.toDegrees(MathUtil.angleDifference(a.heading, b.heading)));
    }

    @Test
    public void spotButtonDrivesThereLocksIgnoresSticksAndReleases() {
        Rig rig = new Rig(Pose.degrees(20, 20, 0));
        rig.controls.fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 40, 40, 90);
        Pose spot = Pose.degrees(40, 40, 90);

        rig.loop(0, 0, 0, 3);
        assertEquals(SpotLock.State.GOING, rig.baygo.getSpotLock().getState());
        // The driver keeps pushing the sticks on the way: the robot ignores them.
        rig.run(0.5, 0, 1, 0.5);
        double took = rig.runUntilLocked(5);
        Pose handover = rig.baygo.getPose();
        assertTrue("locked on the spot", rig.baygo.isLockedOnSpot());
        assertTrue("in about 2 s, took " + took, took < 2.0);
        assertTrue("the lock takes over close to the spot", handover.distanceTo(spot) < 3.0);
        rig.run(0.6, 0, 0, 0);
        Pose arrived = rig.baygo.getPose();
        System.out.printf("Spot lock: locked %.2f s after the press at %s, settled at %s%n", took + 0.52, handover, arrived);
        assertEquals(0, arrived.distanceTo(spot), 0.5);
        assertTrue("heading " + arrived, headingErrorDegrees(arrived, spot) < 2.5);

        // Locked: full sticks do nothing.
        rig.run(1.5, 1, -1, 1);
        Pose held = rig.baygo.getPose();
        assertTrue("sticks ignored while locked: " + held, held.distanceTo(spot) < 0.5);
        assertTrue("heading " + held, headingErrorDegrees(held, spot) < 1.0);

        // Same button again: back to the driver, the sticks drive.
        rig.loop(0, 0, 0, 3);
        assertEquals(SpotLock.State.OFF, rig.baygo.getSpotLock().getState());
        assertEquals(Follower.Mode.TELEOP, rig.follower.getMode());
        rig.run(1.0, 1, 0, 0);
        assertTrue("drives again after the release", rig.baygo.getPose().distanceTo(spot) > 10);
    }

    @Test
    public void lockPushesBackHarderThanAPlainHold() {
        double plain = pushedAway(false);
        double locked = pushedAway(true);
        System.out.printf("Shoved for 3 s at 30%% power: plain hold %.2f in, lock %.2f in%n", plain, locked);
        assertTrue("lock holds better: " + locked + " vs " + plain, locked < plain / 2);
        assertTrue("lock ends close to the spot: " + locked, locked < 0.75);
    }

    /** Holds (24, 24, 0) while another robot pushes along +x at 30 % power; returns the final error. */
    private static double pushedAway(boolean lock) {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants constants = new FollowerConstants();
        SimModel.DEFAULT.applyTo(robot, constants);
        robot.strafeMultiplier = 1.25;
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        Pose spot = Pose.degrees(24, 24, 0);
        follower.setStartingPose(spot);
        if (lock) {
            follower.lock(spot);
            assertTrue(follower.isLocked());
        } else {
            follower.holdPoint(spot);
        }
        robot.externalPush = new Vector2d(0.3, 0.1);
        for (double t = 0; t < 3; t += DT) {
            follower.update();
            robot.step(DT);
        }
        return robot.getPose().distanceTo(spot);
    }

    @Test
    public void speedAndAccelerationAreLimited() {
        double fastStart = speedAfter(0.3, 0, 0);
        double gentleStart = speedAfter(0.3, 0, 50);
        System.out.printf("Speed after 0.3 s: no limit %.1f in/s, 50 in/s^2 limit %.1f in/s%n", fastStart, gentleStart);
        assertTrue("acceleration limit slows the start", gentleStart < fastStart * 0.75);
        assertTrue("about 50 in/s^2: " + gentleStart, gentleStart < 50 * 0.3 + 4);

        Rig rig = new Rig(Pose.degrees(20, 20, 90));
        rig.controls.lock.avoidHive = false;
        rig.controls.spotDriving(30, 0, 0);
        rig.controls.fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 20, 120, 90);
        rig.loop(0, 0, 0, 3);
        rig.runUntilLocked(8);
        System.out.printf("Top speed 30 in/s: peak %.1f in/s%n", rig.peakSpeed);
        assertTrue(rig.baygo.isLockedOnSpot());
        assertTrue("top speed respected: " + rig.peakSpeed, rig.peakSpeed < 32);
        assertTrue("and used: " + rig.peakSpeed, rig.peakSpeed > 22);
    }

    private static double speedAfter(double seconds, double maxSpeed, double acceleration) {
        Rig rig = new Rig(Pose.degrees(20, 20, 90));
        rig.controls.lock.avoidHive = false;
        rig.controls.spotDriving(maxSpeed, acceleration, 0);
        rig.controls.fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 20, 120, 90);
        rig.loop(0, 0, 0, 3);
        rig.run(seconds, 0, 0, 0);
        double speed = rig.speed();
        rig.runUntilLocked(8);
        assertTrue("still gets there", rig.baygo.isLockedOnSpot());
        return speed;
    }

    @Test
    public void lockHereStopsAndPullsBack() {
        Rig rig = new Rig(Pose.degrees(30, 30, 0));
        rig.run(0.8, 1, 0, 0);
        Pose pressedAt = rig.baygo.getPose();
        assertTrue("moving when pressed", rig.speed() > 20);
        DriverCommand command = rig.loop(1, 0, 0, 2);     // default slot 3: R3 = HERE
        assertTrue("locks at once", rig.baygo.isLockedOnSpot());
        assertEquals("rumbles gamepad1", 1, command.lockRumble);
        rig.run(2.0, 1, 0, 0);
        Pose held = rig.baygo.getPose();
        System.out.printf("Lock here: pressed at %s, held at %s%n", pressedAt, held);
        assertTrue("pulled back to where it was pressed: " + held.distanceTo(pressedAt), held.distanceTo(pressedAt) < 1.5);
        rig.loop(0, 0, 0, 2);
        assertFalse(rig.baygo.getSpotLock().isActive());
    }

    @Test
    public void otherButtonsKeepWorkingWhileLocked() {
        Rig rig = new Rig(Pose.degrees(30, 30, 0));
        rig.loop(0, 0, 0, 2);
        assertTrue(rig.baygo.isLockedOnSpot());
        Hive.Cell before = rig.baygo.getHive().getUpCell();
        DriverCommand command = new DriverCommand();
        command.hiveTipped = true;
        rig.baygo.update();
        rig.baygo.drive(command);
        assertTrue("HIVE tipped still works", rig.baygo.getHive().getUpCell() != before);
        assertTrue("still locked", rig.baygo.isLockedOnSpot());
        // Another spot button goes straight to its own spot.
        rig.controls.fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 30, 50, 90);
        rig.loop(0, 0, 0, 3);
        assertEquals(SpotLock.State.GOING, rig.baygo.getSpotLock().getState());
        assertEquals(3, rig.baygo.getSpotLock().getActiveSlot());
        rig.runUntilLocked(4);
        rig.run(0.6, 0, 0, 0);
        assertTrue(rig.baygo.getPose().distanceTo(Pose.degrees(30, 50, 90)) < 0.5);
    }

    @Test
    public void blockedOnTheWayTriesAgain() {
        Rig rig = new Rig(Pose.degrees(20, 30, 0));
        rig.constants.stuckTimeout = 0.5;
        rig.controls.lock.avoidHive = false;
        rig.controls.lock.retryAfter = 0.5;
        rig.controls.fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 44, 30, 0);
        rig.robot.blockX = 30;   // another robot in the way
        rig.loop(0, 0, 0, 3);
        boolean sawBlocked = false;
        for (double t = 0; t < 3 && !sawBlocked; t += DT) {
            rig.loop(0, 0, 0, -1);
            sawBlocked = rig.baygo.getSpotLock().getState() == SpotLock.State.BLOCKED;
        }
        assertTrue("noticed it is blocked", sawBlocked);
        rig.robot.blockX = Double.POSITIVE_INFINITY;   // the other robot moves away
        rig.runUntilLocked(5);
        assertTrue("tried again and got there", rig.baygo.isLockedOnSpot());
        assertTrue(rig.baygo.getSpotLock().getAttempts() >= 2);
        rig.run(0.6, 0, 0, 0);
        assertTrue(rig.baygo.getPose().distanceTo(Pose.degrees(44, 30, 0)) < 0.5);
    }

    @Test
    public void buttonsAreRemappableAndClashesShow() {
        Rig rig = new Rig(Pose.degrees(30, 30, 0));
        ButtonEdges edges = new ButtonEdges();
        double[] pad1 = new double[17];
        double[] pad2 = new double[17];

        // Default: gamepad1 A is spot button 1 (shooting spot).
        pad1[GamepadButton.A.standardIndex()] = 1;
        edges.update(pad1, pad2);
        assertEquals(0, rig.baygo.readButtons(edges, new DriverCommand()).spot);
        edges.update(pad1, pad2);
        assertEquals("held is not pressed again", -1, rig.baygo.readButtons(edges, new DriverCommand()).spot);

        // Move it to gamepad2 Y: gamepad1 A does nothing now, gamepad1 Y still aims.
        rig.controls.spotButton(1, 2, GamepadButton.Y, SpotLock.Spot.SHOOTING);
        pad1 = new double[17];
        edges.update(pad1, pad2);
        pad1[GamepadButton.A.standardIndex()] = 1;
        pad1[GamepadButton.Y.standardIndex()] = 1;
        edges.update(pad1, pad2);
        DriverCommand command = rig.baygo.readButtons(edges, new DriverCommand());
        assertEquals(-1, command.spot);
        assertTrue(command.toggleAim);
        pad2[GamepadButton.Y.standardIndex()] = 1;
        edges.update(pad1, pad2);
        assertEquals(0, rig.baygo.readButtons(edges, new DriverCommand()).spot);

        // A spot button on gamepad1 X wins over "HIVE tipped", and the clash is reported.
        assertTrue(rig.baygo.buttonClashes().isEmpty());
        rig.controls.spotButton(2, 1, GamepadButton.X, SpotLock.Spot.PARK);
        pad1 = new double[17];
        pad2 = new double[17];
        edges.update(pad1, pad2);
        pad1[GamepadButton.X.standardIndex()] = 1;
        edges.update(pad1, pad2);
        command = rig.baygo.readButtons(edges, new DriverCommand());
        assertEquals(1, command.spot);
        assertFalse(command.hiveTipped);
        rig.baygo.useButton("flywheel", 2, GamepadButton.Y);
        List<String> clashes = rig.baygo.buttonClashes();
        System.out.println("Clashes: " + clashes);
        assertEquals(2, clashes.size());
        assertTrue(clashes.contains("gamepad1 X: HIVE tipped + spot 2 (PARK)"));
        assertTrue(clashes.contains("gamepad2 Y: flywheel + spot 1 (SHOOTING)"));
        assertEquals("gamepad2 Y SHOOTING | X PARK | R3 HERE", rig.baygo.spotButtonsHelp());

        // Triggers count past half way.
        rig.controls.spotButton(4, 1, GamepadButton.LEFT_TRIGGER, SpotLock.Spot.FAR_FLOWER);
        pad1 = new double[17];
        edges.update(pad1, pad2);
        pad1[GamepadButton.LEFT_TRIGGER.standardIndex()] = 0.3;
        edges.update(pad1, pad2);
        assertEquals(-1, rig.baygo.readButtons(edges, new DriverCommand()).spot);
        pad1[GamepadButton.LEFT_TRIGGER.standardIndex()] = 0.8;
        edges.update(pad1, pad2);
        assertEquals(3, rig.baygo.readButtons(edges, new DriverCommand()).spot);
    }

    @Test
    public void blueSpotsAreTurnedAround() {
        Rig red = new Rig(Pose.degrees(30, 30, 0));
        SimulatedMecanum robot = new SimulatedMecanum();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        DriverControls controls = new DriverControls().fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 40, 30, 90);
        BaygoRobot blue = new BaygoRobot(follower, Alliance.BLUE, new ShotSolver(), controls);
        red.controls.fixedSpotButton(4, 1, GamepadButton.LEFT_STICK_BUTTON, 40, 30, 90);
        Pose redSpot = red.baygo.spotPose(red.controls.lock.slot4);
        Pose blueSpot = blue.spotPose(controls.lock.slot4);
        assertEquals(40, redSpot.x, 1e-9);
        assertEquals(144 - 40, blueSpot.x, 1e-9);
        assertEquals(144 - 30, blueSpot.y, 1e-9);
        assertEquals(-90, blueSpot.getHeadingDegrees(), 1e-9);
        controls.lock.slot4.mirrorForBlue = false;
        assertEquals(40, blue.spotPose(controls.lock.slot4).x, 1e-9);
    }

    @Test
    public void practiceUsesTheSameSpotButtons() {
        PracticeSession session = new PracticeSession(Alliance.RED, new FollowerConstants(),
                new ShotSolver().speed(20, 2600).speed(70, 3600), new DriverControls(), 1.25, new ShotReadiness());
        double[] none = new double[17];
        double[] a = new double[17];
        a[PracticeSession.A] = 1;
        session.setInput(new double[4], a);
        session.step(DT);
        session.setInput(new double[4], none);
        for (int i = 0; i < 300 && !session.getRobot().isLockedOnSpot(); i++) {
            session.step(DT);
        }
        assertEquals("LOCKED", session.hud().get("lock"));
        for (int i = 0; i < 50; i++) {
            session.step(DT);
        }
        // Sticks do nothing, A again releases.
        Pose locked = session.getRobot().getPose();
        session.setInput(new double[] {1, -1, 0, 0}, none);
        for (int i = 0; i < 50; i++) {
            session.step(DT);
        }
        assertTrue(session.getRobot().getPose().distanceTo(locked) < 0.5);
        session.setInput(new double[4], a);
        session.step(DT);
        assertEquals("OFF", session.hud().get("lock"));
    }
}
