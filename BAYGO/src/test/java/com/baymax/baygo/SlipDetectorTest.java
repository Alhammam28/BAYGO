package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.robot.DriverCommand;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.robot.SlipDetector;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.util.Alliance;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Wheel slip: drive encoders against odometry, traction control, and learning the wheels. */
public class SlipDetectorTest {
    private static final double DT = 0.02;

    @Before
    @After
    public void forgetWheels() {
        SlipDetector.forgetLearned();
    }

    /** One loop: read the wheels, run the detector, apply its power scale, drive, step the physics. */
    private static void loop(SimulatedMecanum robot, SlipDetector detector, double forward, double left, double turn) {
        robot.update();
        detector.update(robot.getWheelSpeeds(), robot.getVelocity(), robot.getPose().heading, robot.clock.seconds());
        robot.setPowerScale(detector.getPowerScale());
        robot.runTeleOp(new Vector2d(forward, left), turn, 1);
        robot.step(DT);
    }

    /** Runs for {@code seconds}; returns the lowest power scale seen. */
    private static double run(SimulatedMecanum robot, SlipDetector detector, double seconds,
                              double forward, double left, double turn) {
        double lowest = 1;
        for (double t = 0; t < seconds; t += DT) {
            loop(robot, detector, forward, left, turn);
            lowest = Math.min(lowest, detector.getPowerScale());
        }
        return lowest;
    }

    @Test
    public void spinningWheelsAreCaughtAndThePowerEasedUntilTheyGrip() {
        SimulatedMecanum robot = new SimulatedMecanum();
        robot.setPose(new Pose(0, 0, 0));
        SlipDetector detector = new SlipDetector();

        run(robot, detector, 3, 1, 0, 0);
        assertTrue("learned the wheels while driving freely", detector.isLearned());
        assertFalse(detector.isSlipping());
        assertEquals(0, detector.getEpisodes());
        assertEquals("the simulated wheels are set up right", 1.0, detector.getForwardRatio(), 0.05);
        assertEquals(1.0, detector.getPowerScale(), 1e-9);

        // A robot (or a wall) right in front: the robot stops, the wheels keep spinning.
        robot.blockX = robot.getPose().x + 1;
        double caught = Double.NaN;
        for (double t = 0; t < 1.0; t += DT) {
            loop(robot, detector, 1, 0, 0);
            if (Double.isNaN(caught) && detector.isSlipping()) {
                caught = t;
            }
        }
        assertTrue("slip caught within half a second: " + caught, caught < 0.5);
        assertTrue(detector.getStatus(), detector.getStatus().startsWith("SLIPPING"));
        assertEquals("one slip, one Ow", 1, detector.getEpisodes());
        assertEquals("power eased to the lowest setting", 0.7, detector.getPowerScale(), 1e-6);
        assertEquals("the drivetrain got the eased power", 0.7, robot.getPowerScale(), 1e-6);

        // The way clears: the wheels grip again and full power comes back.
        robot.blockX = Double.POSITIVE_INFINITY;
        run(robot, detector, 2, 1, 0, 0);
        assertFalse(detector.isSlipping());
        assertEquals(1.0, detector.getPowerScale(), 1e-9);
        assertEquals("grip OK", detector.getStatus());
        assertEquals(1, detector.getEpisodes());
        assertEquals(0, detector.getRelearned());
    }

    @Test
    public void aWrongWheelSizeIsLearnedNotTakenForSlip() {
        SimulatedMecanum robot = new SimulatedMecanum();
        robot.wheelSpeedError = 1.4;   // like a wheel diameter set 40 % too big
        robot.setPose(new Pose(0, 0, 0));
        SlipDetector detector = new SlipDetector();

        double lowest = run(robot, detector, 2, 1, 0, 0);
        lowest = Math.min(lowest, run(robot, detector, 2, 0, 1, 0));
        lowest = Math.min(lowest, run(robot, detector, 2, 1, 1, 0));
        lowest = Math.min(lowest, run(robot, detector, 2, -1, 0, 0));
        lowest = Math.min(lowest, run(robot, detector, 2, 0, -1, 0));
        lowest = Math.min(lowest, run(robot, detector, 2, 0.6, 0, 0.5));
        lowest = Math.min(lowest, run(robot, detector, 1, 0, 0, 0));

        assertEquals("no slip in free driving", 0, detector.getEpisodes());
        assertEquals("never eased", 1.0, lowest, 1e-9);
        assertEquals("learned the wheels read 1.4 times too fast", 1 / 1.4, detector.getForwardRatio(), 0.03);
        assertTrue("learned the slower strafe: " + detector.getStrafeRatio(),
                detector.getStrafeRatio() > 0.5 && detector.getStrafeRatio() < 0.62);
        assertEquals(0, detector.getRelearned());

        // The next detector (TeleOp after autonomous) starts with what was learned.
        SlipDetector teleOp = new SlipDetector();
        assertTrue(teleOp.isLearned());
        assertEquals(detector.getForwardRatio(), teleOp.getForwardRatio(), 1e-9);
    }

    @Test
    public void baymaxSaysOwWhenTheWheelsSpinAgainstAWall() {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants constants = new FollowerConstants();
        SimModel.DEFAULT.applyTo(robot, constants);
        robot.strafeMultiplier = 1.25;
        robot.fieldSize = 144;
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        DriverControls controls = new DriverControls();
        BaygoRobot baygo = new BaygoRobot(follower, Alliance.RED, new ShotSolver(), controls);
        double forward = BioBuzz.driverForward(Alliance.RED);
        baygo.setStartingPose(new Pose(72, 72, forward));
        baygo.startTeleOp();

        // Full stick toward the wall: about a second of free driving, then pushing the wall.
        for (double t = 0; t < 4; t += DT) {
            DriverCommand command = new DriverCommand();
            command.forward = 1;
            baygo.update();
            baygo.drive(command);
            robot.step(DT);
        }
        SlipDetector slip = baygo.getSlipDetector();
        assertTrue(slip.isLearned());
        assertTrue("slipping against the wall: " + slip.getStatus(), slip.isSlipping());
        assertEquals(1, slip.getEpisodes());
        assertTrue("eased: " + robot.getPowerScale(), robot.getPowerScale() < 0.75);
        Baymax.Ow ow = baygo.baymax().getLastOw();
        assertNotNull("BAYMAX said Ow", ow);
        assertEquals("Wheels", ow.part);

        // Back off the wall: grip again, full power.
        for (double t = 0; t < 1.5; t += DT) {
            DriverCommand command = new DriverCommand();
            command.forward = -1;
            baygo.update();
            baygo.drive(command);
            robot.step(DT);
        }
        assertFalse(slip.isSlipping());
        assertEquals(1.0, robot.getPowerScale(), 1e-9);

        // Switched off on the dashboard: no easing at all.
        controls.slip.enabled = false;
        baygo.update();
        assertEquals(1.0, robot.getPowerScale(), 1e-9);
        assertEquals("off", slip.getStatus());
    }
}
