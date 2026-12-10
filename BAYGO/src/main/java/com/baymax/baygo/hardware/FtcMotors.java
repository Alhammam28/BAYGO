package com.baymax.baygo.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Iterator;

/**
 * Connects BAYGO mechanisms to the robot: builds a {@link MotorGroup} from the robot configuration
 * (missing motors are skipped, so OpModes run while the robot is being built) and reads the
 * battery voltage without slowing the loop down.
 */
public final class FtcMotors {
    private FtcMotors() {
    }

    /** The motors of {@code config} found in the robot configuration. */
    public static MotorGroup group(HardwareMap hardwareMap, MotorGroup.Config config) {
        MotorIO[] motors = new MotorIO[MotorGroup.MAX_MOTORS];
        for (int i = 0; i < MotorGroup.MAX_MOTORS; i++) {
            MotorGroup.Slot slot = config.slot(i);
            if (!slot.isUsed()) {
                continue;
            }
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, slot.name.trim());
            if (motor != null) {
                motors[i] = new FtcMotor(slot.name.trim(), motor);
            }
        }
        return new MotorGroup(config, motors);
    }

    /** Battery voltage from the hub, read at most four times a second (each read costs loop time). */
    public static VoltageSource battery(HardwareMap hardwareMap) {
        Iterator<VoltageSensor> sensors = hardwareMap.voltageSensor.iterator();
        if (!sensors.hasNext()) {
            return VoltageSource.NOMINAL;
        }
        final VoltageSensor sensor = sensors.next();
        return new VoltageSource() {
            private double volts = 12;
            private double lastRead = Double.NEGATIVE_INFINITY;

            @Override
            public double volts() {
                double now = System.nanoTime() * 1e-9;
                if (now - lastRead > 0.25) {
                    double reading = sensor.getVoltage();
                    if (reading > 1) {
                        volts = reading;
                    }
                    lastRead = now;
                }
                return volts;
            }
        };
    }

    /** The FTC motor behind a MotorIO (null in a simulation). */
    public static DcMotorEx dcMotor(MotorIO motor) {
        return motor instanceof FtcMotor ? ((FtcMotor) motor).motor : null;
    }

    /** A DcMotorEx as a {@link MotorIO}: power, encoder, current, direction, brake. */
    public static final class FtcMotor implements MotorIO {
        private final String name;
        private final DcMotorEx motor;

        public FtcMotor(String name, DcMotorEx motor) {
            this.name = name;
            this.motor = motor;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public void setPower(double power) {
            motor.setPower(power);
        }

        @Override
        public double getPosition() {
            return motor.getCurrentPosition();
        }

        @Override
        public double getVelocity() {
            return motor.getVelocity();
        }

        @Override
        public double getCurrent() {
            return motor.getCurrent(CurrentUnit.AMPS);
        }

        @Override
        public void setReversed(boolean reversed) {
            motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }

        @Override
        public void setBrake(boolean brake) {
            motor.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        }

        @Override
        public void resetEncoder() {
            DcMotor.RunMode mode = motor.getMode();
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(mode == DcMotor.RunMode.STOP_AND_RESET_ENCODER ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : mode);
            // With AUTO bulk caching this read may still be the cached count from before the reset;
            // it uses up that cached value, so the next read (MotorGroup sets its zero) is a fresh one.
            motor.getCurrentPosition();
        }

        public DcMotorEx getMotor() {
            return motor;
        }
    }
}
