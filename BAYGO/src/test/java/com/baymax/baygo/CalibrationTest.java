package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.ServoIO;
import com.baymax.baygo.hardware.ServoModel;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.ServoMechanism;
import com.baymax.baygo.mechanisms.Turret;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.baymax.baygo.sim.SimulatedMechanism;

import org.junit.Test;

import java.util.Map;

/** The motor and servo catalog, the models in the configs, and setting zero and limits by hand. */
public class CalibrationTest {
    @Test
    public void goBildaTicksAreTwentyEightTimesTheRatio() {
        MotorModel[] gobilda = {MotorModel.GOBILDA_6000_RPM, MotorModel.GOBILDA_1620_RPM, MotorModel.GOBILDA_1150_RPM,
                MotorModel.GOBILDA_435_RPM, MotorModel.GOBILDA_312_RPM, MotorModel.GOBILDA_223_RPM, MotorModel.GOBILDA_117_RPM,
                MotorModel.GOBILDA_84_RPM, MotorModel.GOBILDA_60_RPM, MotorModel.GOBILDA_43_RPM, MotorModel.GOBILDA_30_RPM};
        for (MotorModel model : gobilda) {
            assertEquals(model.name(), 28 * model.gearRatio, model.ticksPerRevolution, 0.005 * model.ticksPerRevolution);
            assertEquals(model.name() + " free speed", 6000 / model.gearRatio, model.freeRpm, 0.07 * model.freeRpm);
            assertTrue(model.stallTorqueNm > 0);
        }
        assertEquals(384.5, MotorModel.GOBILDA_435_RPM.ticksPerRevolution, 1e-9);
        assertEquals(537.7, MotorModel.GOBILDA_312_RPM.ticksPerRevolution, 1e-9);
        assertEquals(1.834, MotorModel.GOBILDA_435_RPM.stallTorqueNm, 0.001);   // 18.7 kg cm
    }

    @Test
    public void revUltraPlanetaryUsesTheRealCartridgeRatios() {
        assertEquals(84.0 / 29.0, MotorModel.REV_HD_HEX_3.gearRatio, 1e-12);
        double twenty = 76.0 / 21.0 * 68.0 / 13.0;
        assertEquals(28 * twenty, MotorModel.REV_HD_HEX_20.ticksPerRevolution, 1e-9);
        assertEquals(6000 / twenty, MotorModel.REV_HD_HEX_20.freeRpm, 1e-9);
        assertEquals(560, MotorModel.REV_HD_HEX_SPUR_20.ticksPerRevolution, 1e-9);
        assertEquals(1120, MotorModel.REV_HD_HEX_SPUR_40.ticksPerRevolution, 1e-9);
        assertEquals(288, MotorModel.REV_CORE_HEX.ticksPerRevolution, 1e-9);
        assertEquals(125, MotorModel.REV_CORE_HEX.freeRpm, 1e-9);
        System.out.println("REV HD Hex 20:1 UltraPlanetary: " + MotorModel.REV_HD_HEX_20.describe());

        // Short names for the dashboard lists.
        assertEquals("goBILDA 435 rpm (13.7:1)", MotorModel.GOBILDA_435_RPM.toString());
        assertEquals("goBILDA 6000 rpm (1:1)", MotorModel.GOBILDA_6000_RPM.toString());
        assertEquals("REV HD Hex 20:1 (UltraPlanetary)", MotorModel.REV_HD_HEX_20.toString());
        assertEquals("REV HD Hex 40:1 (spur)", MotorModel.REV_HD_HEX_SPUR_40.toString());
        assertEquals("REV HD Hex (no gearbox)", MotorModel.REV_HD_HEX.toString());
        assertEquals("Axon MINI+", ServoModel.AXON_MINI_PLUS.toString());
        assertEquals("goBILDA Super Speed (25-4)", ServoModel.GOBILDA_SUPER_SPEED.toString());
    }

    @Test
    public void servoModelsKnowTheirTravelAndPulses() {
        assertEquals(300, ServoModel.GOBILDA_TORQUE.rangeDegrees, 0);
        assertEquals(270, ServoModel.REV_SMART_SERVO.rangeDegrees, 0);
        assertEquals(355, ServoModel.AXON_MAX_PLUS.rangeDegrees, 0);
        for (ServoModel model : ServoModel.values()) {
            if (!model.isCustom()) {
                assertEquals(model.name(), 500, model.pulseMinUs, 0);
                assertEquals(model.name(), 2500, model.pulseMaxUs, 0);
                assertTrue(model.degreesPerSecond() > 100);
            }
        }
        assertEquals("60 deg in 0.043 s", 60 / 0.043, ServoModel.GOBILDA_SUPER_SPEED.degreesPerSecond(), 1e-6);
        assertEquals(60 / 0.20, ServoModel.GOBILDA_TORQUE.degreesPerSecond(), 1e-6);
    }

    @Test
    public void configsWorkOutTheTicksFromTheModel() {
        Turret.Config turret = new Turret.Config().model(MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0);
        assertEquals(103.8 * 139.0 / 14.0, turret.ticksPerTurretRevolution, 1e-9);
        PositionMechanism.Config slide = new PositionMechanism.Config().spool(MotorModel.GOBILDA_312_RPM, 1, 1.5);
        assertEquals(537.7 / (Math.PI * 1.5), slide.ticksPerUnit, 1e-9);
        assertEquals("in", slide.unit());
        PositionMechanism.Config arm = new PositionMechanism.Config().degrees(MotorModel.REV_CORE_HEX, 1);
        assertEquals(0.8, arm.ticksPerUnit, 1e-12);
        assertEquals("deg", arm.unit());
        VelocityMechanism.Config intake = new VelocityMechanism.Config().model(MotorModel.GOBILDA_1150_RPM, 1);
        assertEquals(145.1, intake.ticksPerRevolution, 1e-9);
        assertEquals(1.0 / 1150, intake.kV, 1e-12);
        // The drivetrain's free speed (MecanumConstants.freeSpeed) is the wheel speed of its motor model.
        assertEquals(435 / 60.0 * Math.PI * 104 / 25.4, MotorModel.GOBILDA_435_RPM.wheelSpeed(104 / 25.4, 1), 1e-9);
        assertTrue(Double.isNaN(MotorModel.CUSTOM.wheelSpeed(4, 1)));
        Map<String, Object> info = turret.partInfo();
        assertTrue(info.toString(), String.valueOf(info.get("motor")).contains("1620"));
        System.out.println("Turret part: " + info);

        // A model picked on the dashboard applies on the next update.
        SimulatedMechanism sim = new SimulatedMechanism(false);
        PositionMechanism.Config live = new PositionMechanism.Config().ticksPerUnit(10);
        PositionMechanism mechanism = new PositionMechanism(new MotorGroup(new MotorGroup.Config().motor("m"), sim.motor(0)), live, sim.clock());
        live.motorModel = MotorModel.GOBILDA_435_RPM;
        live.spoolDiameter = 1.0;
        mechanism.update();
        assertEquals(384.5 / Math.PI, live.ticksPerUnit, 1e-9);
    }

    @Test
    public void turretLimitsAreSetByTurningItByHand() {
        Turret.Config config = new Turret.Config().model(MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0)
                .limits(Math.toRadians(-180), Math.toRadians(180));
        SimulatedMechanism sim = new SimulatedMechanism(false);   // positions in degrees
        sim.ticksPerUnit = config.ticksPerTurretRevolution / 360.0;
        Turret turret = new Turret(new MotorGroup(new MotorGroup.Config().motor("turret"), sim.motor(0)), config);

        turret.setFree(true);
        assertTrue(turret.isFree());
        turret.update();
        assertEquals("free: no power", 0, turret.getPower(), 0);
        sim.setPosition(-172.5);                  // turned by hand all the way right
        turret.setLimitHere(false);
        sim.setPosition(168);                     // all the way left
        turret.setLimitHere(true);
        assertEquals(-172.5, turret.lowerLimit(), 1e-6);
        assertEquals(168, turret.upperLimit(), 1e-6);

        // Marked the other way round: still in order.
        sim.setPosition(150);
        turret.setLimitHere(false);
        sim.setPosition(-150);
        turret.setLimitHere(true);
        assertEquals(-150, turret.lowerLimit(), 1e-6);
        assertEquals(150, turret.upperLimit(), 1e-6);

        // Zero after marking: pointing forward (the sim is at 12 degrees of its own scale). The marked
        // ends are places on the robot, so they keep their places: 12 degrees less in the new count.
        sim.setPosition(12);
        turret.zeroHere();
        assertEquals(0, turret.position(), 1e-6);
        assertEquals(-162, turret.lowerLimit(), 1e-6);
        assertEquals(138, turret.upperLimit(), 1e-6);
        sim.setPosition(42);
        assertEquals(30, turret.position(), 1e-6);

        // Aiming keeps inside the new limits: 170 deg is out of reach, it stops at the limit side.
        turret.setFree(false);
        turret.aim(Math.toRadians(170));
        assertTrue("target inside the limits: " + Math.toDegrees(turret.getTargetAngle()),
                Math.toDegrees(turret.getTargetAngle()) <= 138 + 1e-6);

        // Limits from the code are counted from the zero: a new zero does not move them.
        Turret.Config fresh = new Turret.Config().model(MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0)
                .limits(Math.toRadians(-180), Math.toRadians(180));
        SimulatedMechanism other = new SimulatedMechanism(false);
        other.ticksPerUnit = fresh.ticksPerTurretRevolution / 360.0;
        Turret second = new Turret(new MotorGroup(new MotorGroup.Config().motor("turret"), other.motor(0)), fresh);
        other.setPosition(40);                    // powered on pointing 40 degrees off
        second.zeroHere();
        assertEquals(-180, second.lowerLimit(), 1e-6);
        assertEquals(180, second.upperLimit(), 1e-6);
        System.out.printf("Turret limits by hand: %.1f to %.1f deg%n", turret.lowerLimit(), turret.upperLimit());
    }

    @Test
    public void slideZeroAndLimitsByHand() {
        SimulatedMechanism sim = new SimulatedMechanism(false, true);
        PositionMechanism.Config config = new PositionMechanism.Config().spool(MotorModel.GOBILDA_312_RPM, 1, 1.5).limits(0, 30);
        sim.ticksPerUnit = config.ticksPerUnit;
        MotorGroup motors = new MotorGroup(new MotorGroup.Config().motor("left").motor("right", true), sim.motor(0), sim.motor(1));
        PositionMechanism slide = new PositionMechanism(motors, config, sim.clock());
        sim.setPosition(2.5);                     // the encoder count is off: zero it at the bottom
        slide.setFree(true);
        slide.zeroHere();
        assertEquals(0, slide.position(), 1e-9);
        sim.setPosition(2.5 + 27.25);             // pulled up by hand to the top
        slide.setLimitHere(true);
        assertEquals(27.25, slide.upperLimit(), 1e-6);
        assertEquals(0, slide.lowerLimit(), 1e-9);
        slide.setFree(false);
        assertFalse(slide.isFree());
        slide.setTarget(40);
        assertEquals("the target stays under the new top", 27.25, slide.getTarget(), 1e-6);
    }

    /** A servo that remembers what it was sent. */
    private static final class FakeServo implements ServoIO {
        double position = Double.NaN;
        double pulseMin;
        double pulseMax;
        boolean enabled = true;

        public String name() {
            return "fake";
        }

        public void setPosition(double newPosition) {
            position = newPosition;
        }

        public void setPulseRange(double minUs, double maxUs) {
            pulseMin = minUs;
            pulseMax = maxUs;
        }

        public void setEnabled(boolean on) {
            enabled = on;
        }

        public void setReversed(boolean reversed) {
        }
    }

    @Test
    public void servoInDegreesWithLimitsSpeedAndZero() {
        ManualClock clock = new ManualClock();
        FakeServo servo = new FakeServo();
        ServoMechanism.Config config = new ServoMechanism.Config().servo("wrist").model(ServoModel.GOBILDA_TORQUE).limits(-90, 90);
        ServoMechanism wrist = new ServoMechanism(config, clock, servo);
        wrist.update();
        assertEquals("the model's pulse range", 500, servo.pulseMin, 0);
        assertEquals(2500, servo.pulseMax, 0);
        wrist.setAngle(30);
        wrist.update();
        assertEquals(0.5 + 30.0 / 300, servo.position, 1e-12);
        wrist.setAngle(200);
        wrist.update();
        assertEquals("clamped to 90 deg", 0.8, servo.position, 1e-12);

        // Smooth moves at 100 deg/s.
        config.maxSpeed = 100;
        wrist.setAngle(-90);
        for (int i = 0; i < 10; i++) {
            clock.advance(0.1);
            wrist.update();
        }
        assertEquals("1 s at 100 deg/s from 90", -10, wrist.getAngle(), 1e-6);
        for (int i = 0; i < 10; i++) {
            clock.advance(0.1);
            wrist.update();
        }
        assertEquals(-90, wrist.getAngle(), 1e-6);
        config.maxSpeed = 0;

        // Calibration: jog past the old limits (inside the servo's travel), mark, zero.
        wrist.jog(1, 2.0);                        // 90 deg/s for 2 s from -90
        assertEquals(90, wrist.getAngle(), 1e-6);
        wrist.jog(1, 2.0);
        assertEquals("not past the end of the servo's travel", 150, wrist.getAngle(), 1e-6);
        wrist.setLimitHere(true);
        assertEquals(150, wrist.upperLimit(), 1e-6);
        wrist.jog(-1, 1.0);                       // back to 60
        wrist.zeroHere();
        assertEquals(0, wrist.getAngle(), 1e-9);
        assertEquals("the marked end stays at the same place: 150 - 60", 90, wrist.upperLimit(), 1e-6);
        assertEquals("the code's end is counted from the zero", -90, wrist.lowerLimit(), 1e-6);
        assertEquals(0.5 + 60.0 / 300, config.zeroPosition, 1e-9);
        assertEquals("the same spot is now 0 deg", 0.7, servo.position, 1e-9);

        wrist.setFree(true);
        assertFalse(servo.enabled);
        wrist.setAngle(10);
        assertTrue("setAngle wakes it up", servo.enabled);
        System.out.println("Wrist part: " + config.partInfo());
    }
}
