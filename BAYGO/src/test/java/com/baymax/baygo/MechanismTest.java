package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.dashboard.TuningRegistry;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.StallGuard;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.sim.SimulatedMechanism;
import com.baymax.baygo.tuning.DirectionCheck;
import com.baymax.baygo.tuning.DriveDirectionCheck;
import com.baymax.baygo.tuning.GravityFinder;
import com.baymax.baygo.tuning.PositionAutoTuner;
import com.baymax.baygo.tuning.VelocitySweep;

import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/** PIDF for every kind of mechanism: slides, arms, shooters, intakes, with several motors each. */
public class MechanismTest {
    private static final double DT = 0.02;

    /** A vertical slide on a 1.5 in spool, two 312 rpm motors, the right one mounted mirrored. */
    private static SimulatedMechanism slide() {
        SimulatedMechanism sim = new SimulatedMechanism(false, true);
        sim.freeSpeed = 25;
        sim.stallAcceleration = 2000;
        sim.load = SimulatedMechanism.Load.ELEVATOR;
        sim.gravity = 386;
        sim.friction = 80;
        sim.minPosition = 0;
        sim.maxPosition = 32;
        sim.ticksPerUnit = 537.7 / (Math.PI * 1.5);
        return sim;
    }

    private static PositionMechanism.Config slideConfig(boolean rightReversed) {
        return new PositionMechanism.Config()
                .motor("liftLeft")
                .motor("liftRight", rightReversed)
                .spool(537.7, 1, 1.5)
                .limits(0, 30)
                .elevator(0.1);
    }

    private static PositionMechanism build(SimulatedMechanism sim, PositionMechanism.Config config) {
        return new PositionMechanism(new MotorGroup(config.motors, sim.motor(0), sim.motor(1)), config, sim.clock());
    }

    private static void run(PositionMechanism mechanism, SimulatedMechanism sim, double seconds) {
        for (double t = 0; t < seconds; t += DT) {
            mechanism.update();
            sim.step(DT);
        }
    }

    @Test
    public void twoMotorSlideGoesThereHoldsAndStaysInItsLimits() {
        SimulatedMechanism sim = slide();
        PositionMechanism lift = build(sim, slideConfig(true).profile(20, 80).feedforward(1.0 / 25, 0, 0.02));
        lift.setTarget(20);
        double peakSpeed = 0;
        double overshoot = 0;
        double arrived = -1;
        for (double t = 0; t < 3; t += DT) {
            lift.update();
            sim.step(DT);
            peakSpeed = Math.max(peakSpeed, sim.getVelocity());
            overshoot = Math.max(overshoot, sim.getPosition() - 20);
            if (arrived < 0 && lift.isAtTarget()) {
                arrived = t;
            }
        }
        System.out.printf("Slide 0 -> 20 in: at target after %.2f s, peak %.1f in/s, overshoot %.2f in, hold power %.3f%n",
                arrived, peakSpeed, overshoot, lift.getPower());
        assertTrue("arrives: " + arrived, arrived > 0 && arrived < 1.6);
        assertTrue("profile top speed respected: " + peakSpeed, peakSpeed < 21.5);
        assertTrue("small overshoot: " + overshoot, overshoot < 0.5);
        assertEquals(20, sim.getPosition(), 0.3);
        assertEquals("holds with about kG", 0.1, lift.getPower(), 0.06);

        lift.setTarget(45);
        assertEquals("kept inside max", 30, lift.getTarget(), 1e-9);
        lift.setTarget(0);
        run(lift, sim, 2.5);
        assertEquals(0, sim.getPosition(), 0.5);
        assertEquals("rests at the bottom: motors off", 0, lift.getPower(), 1e-9);

        // Manual: full stick up for half a second moves the target up, release holds it.
        for (double t = 0; t < 0.5; t += DT) {
            lift.manual(1);
            lift.update();
            sim.step(DT);
        }
        run(lift, sim, 1.0);
        double held = sim.getPosition();
        assertTrue("manual moved it up: " + held, held > 5 && held < 12);
        run(lift, sim, 1.0);
        assertEquals("and holds there", held, sim.getPosition(), 0.3);
    }

    @Test
    public void aMotorTurningTheWrongWayIsFoundFixedAndCannotBurnOut() {
        SimulatedMechanism sim = slide();
        sim.setPosition(10);
        PositionMechanism.Config config = slideConfig(false);   // wrong: the mirrored motor is not reversed
        PositionMechanism lift = build(sim, config);
        lift.resetPosition(10);
        lift.setTarget(20);
        run(lift, sim, 2.0);
        System.out.println("Motors fighting: " + lift.getMessage());
        assertTrue("stall protection switched the motors off", lift.isStalled());
        assertEquals(0, lift.getPower(), 1e-9);
        assertTrue(lift.status().contains("STALLED"));
        lift.setTarget(20);
        lift.update();
        assertEquals("the same command does not start it again", 0, lift.getPower(), 1e-9);

        DirectionCheck check = new DirectionCheck(lift.getMotors());
        check.start(sim.clock().seconds());
        for (int i = 0; i < 500 && !check.update(sim.clock().seconds()); i++) {
            sim.step(DT);
        }
        System.out.println("Direction check: " + check.lines());
        assertEquals(Arrays.asList(2), check.reversedMotors());
        assertEquals(DirectionCheck.Result.OK, check.result(0));
        List<String> changes = check.fix();
        assertEquals(1, changes.size());
        assertTrue("fixed live in the config", config.motors.motor2.reversed);

        lift.setTarget(15);
        run(lift, sim, 2.0);
        assertFalse(lift.isStalled());
        assertEquals("works after the fix", 15, sim.getPosition(), 0.4);
    }

    @Test
    public void flippingAMotorOnTheDashboardKeepsThePosition() {
        SimulatedMechanism sim = slide();
        sim.setPosition(12);
        PositionMechanism.Config config = slideConfig(true);
        PositionMechanism lift = build(sim, config);
        lift.resetPosition(12);
        lift.setTarget(12);
        run(lift, sim, 0.5);
        double before = lift.getPosition();
        // The measuring motor is flipped (and flipped back): the reading must not jump to -12.
        config.motors.motor1.reversed = true;
        lift.update();
        assertEquals(before, lift.getPosition(), 0.05);
        config.motors.motor1.reversed = false;
        run(lift, sim, 0.5);
        assertEquals(12, lift.getPosition(), 0.3);
        assertEquals(12, sim.getPosition(), 0.3);
    }

    @Test
    public void armHoldsAgainstGravityAtAnyAngle() {
        SimulatedMechanism sim = new SimulatedMechanism(false);
        sim.freeSpeed = 120;            // degrees/s
        sim.stallAcceleration = 3000;
        sim.load = SimulatedMechanism.Load.ARM;
        sim.gravity = 900;              // degrees/s^2 when level
        sim.friction = 60;
        sim.minPosition = -30;
        sim.maxPosition = 200;
        sim.ticksPerUnit = 537.7 * 5 / 360.0;
        PositionMechanism.Config config = new PositionMechanism.Config()
                .motor("arm")
                .degrees(537.7, 1 / 5.0)
                .limits(-30, 180)
                .arm(0.3, 0)
                .pidf(0.04, 0, 0.002, 0.02)
                .feedforward(1.0 / 120, 0, 0.02)
                .profile(90, 300)
                .tolerance(1.5);
        config.restAtBottom = false;
        PositionMechanism arm = new PositionMechanism(new MotorGroup(config.motors, sim.motor(0)), config, sim.clock());
        for (double target : new double[] {45, 90, 135, 0}) {
            arm.setTarget(target);
            run(arm, sim, 3.0);
            System.out.printf("Arm at %.0f deg: %.2f deg, power %.3f%n", target, sim.getPosition(), arm.getPower());
            assertEquals("arm reaches " + target, target, sim.getPosition(), 2.0);
        }
    }

    @Test
    public void theEncoderCountCarriesOverFromAutoToTeleOp() {
        SimulatedMechanism sim = slide();
        PositionMechanism.Config config = slideConfig(true);
        PositionMechanism auto = build(sim, config);
        auto.setTarget(18);
        run(auto, sim, 2.0);
        // TeleOp builds a new one: it must know the slide is still up, not think it is at 0.
        PositionMechanism teleOp = build(sim, config);
        assertEquals(18, teleOp.getPosition(), 0.3);
        teleOp.update();
        assertEquals("motors stay off until a command (nothing moves in INIT)", 0, teleOp.getPower(), 1e-9);
        teleOp.hold();   // start()
        assertEquals("holds where it is, no jump", 18, teleOp.getTarget(), 0.3);
        run(teleOp, sim, 0.5);
        assertEquals(18, sim.getPosition(), 0.3);
    }

    @Test
    public void homingFindsTheBottom() {
        SimulatedMechanism sim = slide();
        sim.setPosition(6);
        PositionMechanism lift = build(sim, slideConfig(true));
        lift.resetPosition(14);    // the code thinks it is at 14, it is really at 6
        lift.home();
        for (int i = 0; i < 250 && lift.isHoming(); i++) {
            lift.update();
            sim.step(DT);
        }
        assertFalse(lift.isHoming());
        assertEquals("homed", lift.getMessage());
        assertEquals("at the bottom stop", 0, sim.getPosition(), 0.1);
        assertEquals("zero is right now", 0, lift.getPosition(), 0.1);
        lift.setTarget(10);
        run(lift, sim, 2.0);
        assertEquals(10, sim.getPosition(), 0.4);
    }

    /** A double shooter: two motors on one wheel, the second mounted mirrored. */
    private static SimulatedMechanism shooter(double volts) {
        SimulatedMechanism sim = new SimulatedMechanism(false, true);
        sim.freeSpeed = 100;          // turns/s: 6000 rpm
        sim.stallAcceleration = 300;
        sim.friction = 3;
        sim.ticksPerUnit = 28;
        sim.voltage = volts;
        return sim;
    }

    private static VelocityMechanism.Config shooterConfig() {
        return new VelocityMechanism.Config()
                .motor("shooterLeft")
                .motor("shooterRight", true)
                .ticks(28, 1)
                .velocity(3000)
                .feedforward(0.03, 1.0 / 6000, 0)
                .pid(0.0006, 0.002, 0)
                .brake(false);
    }

    @Test
    public void shooterHoldsItsSpeedThroughShotsAndBatteryLevels() {
        for (double volts : new double[] {11, 13.5}) {
            SimulatedMechanism sim = shooter(volts);
            VelocityMechanism.Config config = shooterConfig();
            VelocityMechanism shooter = new VelocityMechanism(
                    new MotorGroup(config.motors, sim.motor(0), sim.motor(1)), config, sim.clock(), sim);
            shooter.run(1);
            double atSpeed = -1;
            for (double t = 0; t < 3; t += DT) {
                shooter.update();
                sim.step(DT);
                if (atSpeed < 0 && shooter.isAtSpeed()) {
                    atSpeed = t;
                }
            }
            assertTrue("spins up: " + atSpeed, atSpeed >= 0 && atSpeed < 1.0);
            assertEquals("holds 3000 rpm at " + volts + " V", 3000, shooter.getRpm(), 40);
            sim.slowDown(10);   // a ball: -600 rpm
            double back = -1;
            for (double t = 0; t < 1; t += DT) {
                shooter.update();
                sim.step(DT);
                if (back < 0 && t > 0.05 && shooter.isAtSpeed()) {
                    back = t;
                }
            }
            System.out.printf("Shooter at %.1f V: at speed after %.2f s, back to speed %.2f s after a ball%n", volts, atSpeed, back);
            assertTrue("recovers after a ball: " + back, back > 0 && back < 0.5);
            assertTrue(shooter.getWarning().isEmpty());
            shooter.run(0);
            shooter.update();
            assertEquals("off coasts", 0, shooter.getPower(), 1e-9);
        }

        // Second motor turning the wrong way: they fight, the warning says why.
        SimulatedMechanism sim = shooter(12);
        VelocityMechanism.Config wrong = shooterConfig();
        wrong.motors.motor2.reversed = false;
        VelocityMechanism shooter = new VelocityMechanism(new MotorGroup(wrong.motors, sim.motor(0), sim.motor(1)), wrong, sim.clock(), sim);
        shooter.run(1);
        for (double t = 0; t < 2; t += DT) {
            shooter.update();
            sim.step(DT);
        }
        System.out.println("Shooter motors fighting: " + shooter.getWarning());
        assertTrue(shooter.getWarning().contains("direction check"));
    }

    @Test
    public void intakeWorksInPowerOrSpeedModeAndUnjams() {
        SimulatedMechanism sim = new SimulatedMechanism(false, true);
        sim.freeSpeed = 20;           // turns/s: 1200 rpm
        sim.stallAcceleration = 200;
        sim.friction = 2;
        sim.ticksPerUnit = 145.1;
        VelocityMechanism.Config config = new VelocityMechanism.Config()
                .motor("intakeLeft").motor("intakeRight", true)
                .ticks(145.1, 1)
                .power(0.8)
                .feedforward(0.02, 1.0 / 1200, 0)
                .pid(0.002, 0, 0)
                .pushBack(true);
        config.runRpm = 900;
        VelocityMechanism intake = new VelocityMechanism(new MotorGroup(config.motors, sim.motor(0), sim.motor(1)), config, sim.clock(), sim);
        StallGuard guard = new StallGuard();
        intake.setJamGuard(guard);

        intake.run(1);
        for (double t = 0; t < 1; t += DT) {
            intake.update();
            sim.step(DT);
        }
        assertEquals("POWER: run(1) sends runPower", 0.8, intake.getPower(), 1e-9);
        intake.run(-1);
        intake.update();
        assertEquals("and run(-1) spits out", -0.8, intake.getPower(), 1e-9);

        config.control = VelocityMechanism.Control.VELOCITY;   // switched on the dashboard
        intake.run(1);
        for (double t = 0; t < 1.5; t += DT) {
            intake.update();
            sim.step(DT);
        }
        assertEquals("VELOCITY: run(1) holds runRpm", 900, intake.getRpm(), 40);

        sim.blocked = true;   // a ball stuck sideways
        double reversed = -1;
        for (double t = 0; t < 1; t += DT) {
            intake.update();
            sim.step(DT);
            if (reversed < 0 && intake.getPower() < 0) {
                reversed = t;
            }
        }
        System.out.printf("Intake jam: reversed after %.2f s, %d jam(s)%n", reversed, intake.getJams());
        assertTrue("unjams by itself: " + reversed, reversed > 0 && reversed < 0.6);
        assertEquals(1, intake.getJams());
    }

    @Test
    public void autoTunersMeasureTheMechanism() {
        // kG and kS of the slide.
        SimulatedMechanism sim = slide();
        sim.setPosition(10);
        PositionMechanism lift = build(sim, slideConfig(true).elevator(0));
        lift.resetPosition(10);
        GravityFinder finder = new GravityFinder(lift);
        finder.start(sim.clock().seconds());
        for (int i = 0; i < 2000 && !finder.update(sim.clock().seconds()); i++) {
            sim.step(DT);
        }
        double trueKg = 386.0 / (2 * 2000);
        System.out.println("Gravity finder: " + finder.getMessage() + String.format(" (true kG %.4f)", trueKg));
        assertEquals(GravityFinder.Phase.DONE, finder.getPhase());
        assertEquals(trueKg, finder.kG(), trueKg * 0.1);

        // P and D from the relay test, with that kG.
        sim = slide();
        sim.setPosition(10);
        PositionMechanism.Config tuned = slideConfig(true).elevator(finder.kG());
        lift = build(sim, tuned);
        lift.resetPosition(10);
        PositionAutoTuner relay = new PositionAutoTuner(lift);
        relay.start(sim.clock().seconds());
        for (int i = 0; i < 2000 && !relay.update(sim.clock().seconds()); i++) {
            sim.step(DT);
        }
        System.out.println("Relay: " + relay.getMessage());
        assertEquals(PositionAutoTuner.Phase.DONE, relay.getPhase());
        double[] pid = relay.gains();
        tuned.pidf(pid[0], 0, pid[2], 0.03);
        sim = slide();
        lift = build(sim, tuned);
        lift.setTarget(20);
        double overshoot = 0;
        for (double t = 0; t < 2; t += DT) {
            lift.update();
            sim.step(DT);
            overshoot = Math.max(overshoot, sim.getPosition() - 20);
        }
        assertEquals("tuned gains reach the target", 20, sim.getPosition(), 0.3);
        assertTrue("without much overshoot: " + overshoot, overshoot < 0.5);

        // kV and kS of the shooter.
        SimulatedMechanism wheel = shooter(12.4);
        VelocityMechanism.Config config = shooterConfig();
        VelocityMechanism shooterMechanism = new VelocityMechanism(
                new MotorGroup(config.motors, wheel.motor(0), wheel.motor(1)), config, wheel.clock(), wheel);
        VelocitySweep sweep = new VelocitySweep(shooterMechanism, wheel);
        sweep.start(wheel.clock().seconds());
        for (int i = 0; i < 2000 && !sweep.update(wheel.clock().seconds()); i++) {
            wheel.step(DT);
        }
        System.out.println("Sweep: " + sweep.getMessage());
        assertTrue(sweep.isValid());
        assertEquals(1.0 / 6000, sweep.kV(), 1.0 / 6000 * 0.05);
    }

    @Test
    public void missingMotorsAreSkippedAndEveryMotorIsOnTheDashboard() {
        SimulatedMechanism sim = slide();
        PositionMechanism.Config config = slideConfig(true);
        // Only the left motor is in the robot configuration.
        MotorGroup group = new MotorGroup(config.motors, sim.motor(0), null);
        assertTrue(group.isAvailable());
        assertEquals(1, group.size());
        assertEquals(Arrays.asList("liftRight"), group.getMissing());
        MotorGroup none = new MotorGroup(new PositionMechanism.Config().motor("a").motors);
        assertFalse(none.isAvailable());
        PositionMechanism absent = new PositionMechanism(none, new PositionMechanism.Config(), sim.clock());
        absent.setTarget(5);
        absent.update();
        assertTrue(absent.status().startsWith("MISSING"));

        TuningRegistry registry = new TuningRegistry();
        registry.addObject("Slide", "BaygoConfig.SLIDE", config);
        assertNotNull(registry.get("Slide/motors/motor2/reversed"));
        assertNotNull(registry.get("Slide/motors/motor2/name"));
        assertNotNull(registry.get("Slide/pidf/p"));
        assertNotNull(registry.get("Slide/kG"));
        registry.set("Slide/motors/motor2/reversed", "false");
        assertFalse("the dashboard flips the real config", config.motors.motor2.reversed);
    }

    @Test
    public void driveDirectionCheckFindsABackwardsWheel() {
        for (int wrong = 0; wrong < 4; wrong++) {
            SimulatedMecanum robot = new SimulatedMecanum();
            robot.setPose(Pose.degrees(40, 40, 30));
            robot.wiredBackwards[wrong] = true;
            DriveDirectionCheck check = new DriveDirectionCheck(robot, robot);
            check.start(robot.clock.seconds());
            for (int i = 0; i < 1000 && !check.update(robot.clock.seconds()); i++) {
                robot.step(DT);
            }
            assertEquals(Arrays.asList(DriveDirectionCheck.WHEELS[wrong]), check.reversedWheels());
        }
        SimulatedMecanum fine = new SimulatedMecanum();
        DriveDirectionCheck check = new DriveDirectionCheck(fine, fine);
        check.start(fine.clock.seconds());
        for (int i = 0; i < 1000 && !check.update(fine.clock.seconds()); i++) {
            fine.step(DT);
        }
        System.out.println("Drive direction check: " + check.lines());
        assertTrue(check.reversedWheels().isEmpty());
        for (int i = 0; i < 4; i++) {
            assertEquals(DriveDirectionCheck.Result.OK, check.result(i));
        }
    }

    @Test
    public void finePidfFinishesPathsCloser() {
        double coarse = endError(false);
        double fine = endError(true);
        System.out.printf("Path end error: one PIDF %.2f in, two-stage (fine) PIDF %.2f in%n", coarse, fine);
        assertTrue("fine gains finish closer: " + fine + " vs " + coarse, fine < coarse);
        assertTrue(fine < 0.3);
    }

    private static double endError(boolean useFine) {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants constants = new FollowerConstants();
        SimModel.DEFAULT.applyTo(robot, constants);
        robot.strafeMultiplier = 1.25;
        constants.useFinePIDF = useFine;
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        follower.setStartingPose(Pose.degrees(10, 10, 0));
        follower.followPath(new PathBuilder(Pose.degrees(10, 10, 0)).lineTo(Pose.degrees(60, 30, 90)).build());
        for (double t = 0; t < 6 && follower.isBusy(); t += DT) {
            follower.update();
            robot.step(DT);
        }
        for (int i = 0; i < 25; i++) {
            follower.update();
            robot.step(DT);
        }
        return robot.getPose().distanceTo(Pose.degrees(60, 30, 90));
    }
}
