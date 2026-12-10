package com.baymax.baygo;

import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.PracticeSession;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

/** How driving feels: the practice field has walls and the HIVE, and a released turn stops quickly. */
public class DrivingFeelTest {
    private static final double DT = 0.02;

    @Test
    public void practiceRobotStaysOnTheFieldAndOutOfTheHive() {
        PracticeSession session = new PracticeSession(Alliance.RED, new FollowerConstants().maxVelocity(75),
                new ShotSolver().speed(20, 2600).speed(70, 3600), new DriverControls(), 1.2, new ShotReadiness());
        double[][] moves = {
                {0, -1, 0, 0}, {-1, 0, 0, 0}, {0, 0, -1, 0}, {0, -1, 0, 0}, {1, 0, 0, 0}, {0, 1, 0, 0}, {-1, -1, 0, 0}};
        double worstWall = 0;
        double worstHive = 0;
        for (double[] move : moves) {
            session.setInput(move, new double[17]);
            for (int i = 0; i < 150; i++) {
                session.step(DT);
                Pose pose = session.getRobot().getPose();
                double extent = BioBuzz.ROBOT_HALF_SIZE * (Math.abs(Math.cos(pose.heading)) + Math.abs(Math.sin(pose.heading)));
                worstWall = Math.max(worstWall, Math.max(
                        Math.max(extent - pose.x, pose.x - (BioBuzz.FIELD_SIZE - extent)),
                        Math.max(extent - pose.y, pose.y - (BioBuzz.FIELD_SIZE - extent))));
                double intoX = Math.min(pose.x + extent - (BioBuzz.CENTER - BioBuzz.FRAME_HALF_X),
                        BioBuzz.CENTER + BioBuzz.FRAME_HALF_X - (pose.x - extent));
                double intoY = Math.min(pose.y + extent - (BioBuzz.CENTER - BioBuzz.FRAME_HALF_Y),
                        BioBuzz.CENTER + BioBuzz.FRAME_HALF_Y - (pose.y - extent));
                worstHive = Math.max(worstHive, Math.min(intoX, intoY));
            }
        }
        System.out.printf("Practice walls: worst %.3f in past a wall, %.3f in into the HIVE frame%n", worstWall, worstHive);
        assertTrue("stays on the field: " + worstWall, worstWall < 0.01);
        assertTrue("does not drive through the HIVE: " + worstHive, worstHive < 0.01);
    }

    @Test
    public void practiceSticksFollowTheScreen() {
        for (Alliance alliance : Alliance.values()) {
            PracticeSession session = newSession(alliance);
            // Red starts on the audience wall (bottom), blue on the far wall (top): drive away from it.
            double vertical = alliance.isRed() ? -1 : 1;
            double[] moved = drive(session, new double[] {0, vertical, 0, 0}, 0.6);
            assertTrue(alliance + " stick up/down moves up/down the screen: " + moved[0] + ", " + moved[1],
                    Math.abs(moved[0]) < 2 && moved[1] * -vertical > 10);
            moved = drive(session, new double[] {-1, 0, 0, 0}, 0.6);
            assertTrue(alliance + " stick left moves left: " + moved[0] + ", " + moved[1],
                    moved[0] < -10 && Math.abs(moved[1]) < 2);
        }
        // Driver's view: like at the driver station, forward = away from the alliance wall (red: +x).
        PracticeSession session = newSession(Alliance.RED);
        session.setDriverView(true);
        double[] moved = drive(session, new double[] {0, -1, 0, 0}, 0.6);
        assertTrue("driver's view forward: " + moved[0], moved[0] > 10 && Math.abs(moved[1]) < 2);
    }

    private static PracticeSession newSession(Alliance alliance) {
        return new PracticeSession(alliance, new FollowerConstants().maxVelocity(75),
                new ShotSolver().speed(20, 2600).speed(70, 3600), new DriverControls(), 1.2, new ShotReadiness());
    }

    /** Holds the sticks, lets go and waits; returns how far the robot went (dx, dy). */
    private static double[] drive(PracticeSession session, double[] axes, double seconds) {
        Pose before = session.getRobot().getPose();
        session.setInput(axes, new double[17]);
        for (double t = 0; t < seconds; t += DT) {
            session.step(DT);
        }
        session.setInput(new double[4], new double[17]);
        for (int i = 0; i < 60; i++) {
            session.step(DT);
        }
        Pose after = session.getRobot().getPose();
        return new double[] {after.x - before.x, after.y - before.y};
    }

    @Test
    public void releasedTurnStopsSooner() {
        double coast = spinAfterRelease(0);
        double braked = spinAfterRelease(0.4);
        System.out.printf("Turn released after 0.5 s: coasts %.1f deg, with turnBrake %.1f deg%n", coast, braked);
        assertTrue("brake shortens the spin: " + braked + " vs " + coast, braked < coast * 0.75);
    }

    /** Degrees the robot keeps turning after the turn stick is let go (heading hold on). */
    private static double spinAfterRelease(double turnBrake) {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants constants = new FollowerConstants();
        constants.turnBrake = turnBrake;
        SimModel.DEFAULT.applyTo(robot, constants);
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        follower.setStartingPose(new Pose(72, 30, 0));
        follower.setHeadingHold(true);
        follower.startTeleOpDrive();
        for (double t = 0; t < 0.5; t += DT) {
            follower.setTeleOpDrive(0, 0, 0.85, true);
            follower.update();
            robot.step(DT);
        }
        double released = robot.getPose().heading;
        for (double t = 0; t < 1.5; t += DT) {
            follower.setTeleOpDrive(0, 0, 0, true);
            follower.update();
            robot.step(DT);
        }
        double settled = robot.getPose().heading;
        // ...and heading hold keeps it there afterwards.
        for (double t = 0; t < 1.0; t += DT) {
            follower.setTeleOpDrive(0, 0, 0, true);
            follower.update();
            robot.step(DT);
        }
        assertTrue("holds the heading", Math.abs(MathUtil.angleDifference(robot.getPose().heading, settled)) < Math.toRadians(1));
        return Math.toDegrees(Math.abs(MathUtil.angleDifference(settled, released)));
    }
}
