package com.baymax.baygo.sim;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.hardware.MotorIO;
import com.baymax.baygo.hardware.VoltageSource;

/**
 * A simulated mechanism for tests and the laptop: one or more DC motors driving one load (a slide
 * against gravity, an arm, a roller, a flywheel). Positions are in the mechanism's own units
 * (inches, degrees, turns) and every motor can be mounted mirrored, like the second motor of a
 * slide, so a wrong direction in the config makes the motors fight just like on a real robot.
 */
public final class SimulatedMechanism implements VoltageSource {
    public enum Load {
        /** No gravity: a roller, a turret, a slide lying flat. */
        NONE,
        /** Constant pull down (a vertical slide or lift). */
        ELEVATOR,
        /** Pull that follows the cosine of the angle (positions in degrees, level at {@link #levelAt}). */
        ARM
    }

    /** Speed (units/s) one motor reaches at full power and 12 V with no load. */
    public double freeSpeed = 40;
    /** Acceleration (units/s^2) of one motor at full power from standstill with no load. */
    public double stallAcceleration = 400;
    /** Current of one motor at stall and full power, amps. */
    public double stallCurrent = 9;
    public Load load = Load.NONE;
    /** Gravity's pull in units/s^2 (ELEVATOR: always; ARM: when level). */
    public double gravity = 0;
    /** ARM: the position (degrees) where the arm is level. */
    public double levelAt = 0;
    /** Friction while moving, units/s^2. */
    public double friction = 10;
    /** Hard stops (units). */
    public double minPosition = Double.NEGATIVE_INFINITY;
    public double maxPosition = Double.POSITIVE_INFINITY;
    /** Encoder ticks per unit, as seen by every motor's encoder. */
    public double ticksPerUnit = 30;
    /** Battery voltage. */
    public double voltage = 12;
    /** Something holds the mechanism still (a jammed intake). */
    public boolean blocked;

    private final Motor[] motors;
    private final SimClock clock = new SimClock();
    private double position;
    private double velocity;

    /**
     * @param mirrored one entry per motor: true when that motor is mounted the other way round
     *                 (its positive power moves the mechanism backwards)
     */
    public SimulatedMechanism(boolean... mirrored) {
        motors = new Motor[Math.max(1, mirrored.length)];
        for (int i = 0; i < motors.length; i++) {
            motors[i] = new Motor("motor" + (i + 1), i < mirrored.length && mirrored[i]);
        }
    }

    /** Motor {@code index} (0 = the first) as a MotorIO, to build a MotorGroup from. */
    public Motor motor(int index) {
        return motors[index];
    }

    public int motorCount() {
        return motors.length;
    }

    public SimClock clock() {
        return clock;
    }

    @Override
    public double volts() {
        return voltage;
    }

    public double getPosition() {
        return position;
    }

    public double getVelocity() {
        return velocity;
    }

    public void setPosition(double newPosition) {
        position = newPosition;
        velocity = 0;
    }

    /** A sudden loss of speed, for example a ball taking energy from a flywheel (units/s). */
    public void slowDown(double speed) {
        velocity -= Math.signum(velocity) * Math.min(Math.abs(velocity), speed);
    }

    /** Advances the physics by dt seconds (in small steps) and the clock with it. */
    public void step(double dt) {
        int steps = Math.max(1, (int) Math.ceil(dt / 0.002));
        double h = dt / steps;
        for (int s = 0; s < steps; s++) {
            double drive = 0;
            for (Motor motor : motors) {
                drive += motor.force(velocity);
            }
            double pull = 0;
            if (load == Load.ELEVATOR) {
                pull = gravity;
            } else if (load == Load.ARM) {
                pull = gravity * Math.cos(Math.toRadians(position - levelAt));
            }
            double net = drive - pull;
            if (blocked) {
                velocity = 0;
            } else if (Math.abs(velocity) < 1e-3 && Math.abs(net) <= friction) {
                velocity = 0;   // static friction holds it
            } else {
                double frictionForce = friction * Math.signum(Math.abs(velocity) < 1e-3 ? net : velocity);
                double accel = net - frictionForce;
                double newVelocity = velocity + accel * h;
                if (velocity != 0 && Math.signum(newVelocity) != Math.signum(velocity) && Math.abs(net) <= friction) {
                    newVelocity = 0;   // friction stops it, it does not push it backwards
                }
                velocity = newVelocity;
            }
            position += velocity * h;
            if (position < minPosition) {
                position = minPosition;
                velocity = Math.max(0, velocity);
            } else if (position > maxPosition) {
                position = maxPosition;
                velocity = Math.min(0, velocity);
            }
        }
        clock.advance(dt);
    }

    /** One simulated motor with its encoder. */
    public final class Motor implements MotorIO {
        private final String name;
        private final double mount;
        private boolean reversed;
        private boolean brake = true;
        private double power;
        private double encoderZero;
        /** False: this port has no encoder (reads 0). */
        public boolean hasEncoder = true;

        Motor(String name, boolean mirrored) {
            this.name = name;
            this.mount = mirrored ? -1 : 1;
        }

        /** Force on the load (units/s^2) at this speed. */
        double force(double speed) {
            double applied = power * voltage / 12.0;
            double shaftSpeed = mount * speed / freeSpeed;
            if (power == 0 && !brake) {
                return 0;   // coasting: no back-EMF braking
            }
            return mount * stallAcceleration * (applied - shaftSpeed);
        }

        private double direction() {
            return reversed ? -1 : 1;
        }

        @Override
        public String name() {
            return name;
        }

        @Override
        public void setPower(double newPower) {
            power = direction() * MathUtil.clamp(newPower, -1, 1);
        }

        @Override
        public double getPosition() {
            return hasEncoder ? direction() * (mount * position * ticksPerUnit - encoderZero) : 0;
        }

        @Override
        public double getVelocity() {
            return hasEncoder ? direction() * mount * velocity * ticksPerUnit : 0;
        }

        @Override
        public double getCurrent() {
            double shaftSpeed = mount * velocity / freeSpeed;
            double applied = power * voltage / 12.0;
            return power == 0 && !brake ? 0 : stallCurrent * Math.abs(applied - (blocked ? 0 : shaftSpeed));
        }

        @Override
        public void setReversed(boolean newReversed) {
            if (newReversed != reversed) {
                power = -power;
            }
            reversed = newReversed;
        }

        @Override
        public void setBrake(boolean newBrake) {
            brake = newBrake;
        }

        @Override
        public void resetEncoder() {
            encoderZero = mount * position * ticksPerUnit;
        }

        /** The power reaching this motor, in its own direction. */
        public double appliedPower() {
            return power;
        }
    }
}
