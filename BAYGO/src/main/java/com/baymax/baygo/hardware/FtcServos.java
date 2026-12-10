package com.baymax.baygo.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Connects BAYGO servo mechanisms to the robot configuration (missing servos are skipped). */
public final class FtcServos {
    private FtcServos() {
    }

    /** The servo called {@code name}, or null when it is not in the configuration. */
    public static ServoIO servo(HardwareMap hardwareMap, String name) {
        if (name == null || name.trim().isEmpty()) {
            return null;
        }
        Servo servo = hardwareMap.tryGet(Servo.class, name.trim());
        return servo == null ? null : new FtcServo(name.trim(), servo);
    }

    /** An FTC servo as a {@link ServoIO}. Pulse range and limp mode need a REV hub port (ServoImplEx). */
    public static final class FtcServo implements ServoIO {
        private final String name;
        private final Servo servo;

        public FtcServo(String name, Servo servo) {
            this.name = name;
            this.servo = servo;
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public void setPosition(double position) {
            servo.setPosition(position);
        }

        @Override
        public void setPulseRange(double minUs, double maxUs) {
            if (servo instanceof ServoImplEx) {
                ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(minUs, maxUs));
            }
        }

        @Override
        public void setEnabled(boolean enabled) {
            if (servo instanceof ServoImplEx) {
                if (enabled) {
                    ((ServoImplEx) servo).setPwmEnable();
                } else {
                    ((ServoImplEx) servo).setPwmDisable();
                }
            }
        }

        @Override
        public void setReversed(boolean reversed) {
            servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }

        public Servo getServo() {
            return servo;
        }
    }
}
