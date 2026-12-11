package com.baymax.baygo.sim;

import com.baymax.baygo.drive.Drivetrain;
import com.baymax.baygo.drive.MecanumKinematics;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.Localizer;
import com.baymax.baygo.localization.VelocityEstimator;

/**
 * A simple mecanum robot: motor lag, rolling friction (so tiny powers do not move it) and a slower
 * strafe. It is both drivetrain and localizer, like a robot with perfect odometry. Used by the
 * tests and by the dashboard's Auto Planner, so the planner runs the real BAYGO follower.
 */
public class SimulatedMecanum implements Localizer, Drivetrain, com.baymax.baygo.drive.WheelPowered,
        com.baymax.baygo.drive.WheelSpeeds {
    public final SimClock clock = new SimClock();

    /** Forward speed at full power (in/s). */
    public double topSpeed = 60;
    /** Strafe top speed as a fraction of forward top speed. */
    public double strafeEfficiency = 0.8;
    /** Turn rate at full turn power (rad/s). */
    public double topTurnRate = 4.5;
    /** Time constant of the motor and robot response (s). */
    public double responseTime = 0.35;
    /** Rolling friction (in/s^2). */
    public double friction = 15;
    /** What the drivetrain applies to strafing (1 / strafeEfficiency when tuned). */
    public double strafeMultiplier = 1.25;
    /** An obstacle: the robot cannot move past this x (simulates being blocked). */
    public double blockX = Double.POSITIVE_INFINITY;
    /** Another robot pushing: a field-frame push measured as a fraction of this robot's full power. */
    public Vector2d externalPush = Vector2d.ZERO;
    /** A twisting shove (for example a defender hitting a corner), as a fraction of full turning power. */
    public double externalTurn = 0;
    /**
     * Wheels wired backwards on this simulated robot ({front left, back left, front right, back
     * right}): positive power turns them backwards, like a motor whose direction is wrong in the config.
     */
    public final boolean[] wiredBackwards = new boolean[4];
    /** Field walls (practice): the robot stays inside a square field of this size. 0 = no walls. */
    public double fieldSize = 0;
    /** Half the robot's side (inches), for walls and obstacles. */
    public double robotHalfSize = 9;
    /**
     * The drive encoders read this many times the true wheel speed (1 = right). 1.4 is like a wrong
     * wheel diameter in the settings: the slip detector has to learn it instead of calling it slip.
     */
    public double wheelSpeedError = 1;
    private final java.util.List<double[]> obstacles = new java.util.ArrayList<>();

    private double x;
    private double y;
    private double heading;
    private double forwardSpeed;
    private double leftSpeed;
    private double turnRate;
    private double[] wheelPowers = new double[4];
    /**
     * Wheel surface speeds (in/s). They follow the motor powers like the robot does, but walls,
     * obstacles and pushes do not stop them: blocked wheels keep spinning on the mat, like real ones.
     */
    private final double[] wheelSpeeds = new double[4];
    private double powerScale = 1;
    private final VelocityEstimator estimator = new VelocityEstimator(0.3);
    private Pose measuredVelocity = Pose.ZERO;

    @Override
    public void runFollower(Vector2d correction, Vector2d drive, double turn, double maxPower) {
        wheelPowers = scaled(MecanumKinematics.followerPowers(correction, drive, turn, maxPower, strafeMultiplier));
    }

    @Override
    public void runTeleOp(Vector2d translation, double turn, double maxPower) {
        wheelPowers = scaled(MecanumKinematics.teleOpPowers(translation, turn, maxPower, strafeMultiplier));
    }

    private double[] scaled(double[] powers) {
        for (int i = 0; i < powers.length; i++) {
            powers[i] *= powerScale;
        }
        return powers;
    }

    @Override
    public double[] getWheelSpeeds() {
        double[] speeds = new double[4];
        for (int i = 0; i < 4; i++) {
            speeds[i] = wheelSpeeds[i] * wheelSpeedError;
        }
        return speeds;
    }

    @Override
    public void setPowerScale(double scale) {
        powerScale = Double.isNaN(scale) ? 1 : MathUtil.clamp(scale, 0, 1);
    }

    @Override
    public double getPowerScale() {
        return powerScale;
    }

    @Override
    public void stop() {
        wheelPowers = new double[4];
    }

    @Override
    public void update() {
        measuredVelocity = estimator.update(getPose(), clock.seconds());
    }

    @Override
    public Pose getPose() {
        return new Pose(x, y, heading);
    }

    @Override
    public void setPose(Pose pose) {
        x = pose.x;
        y = pose.y;
        heading = pose.heading;
        estimator.reset();
    }

    @Override
    public Pose getVelocity() {
        return measuredVelocity;
    }

    /** Shoves the robot, like another robot bumping into it. */
    public void push(double dx, double dy, double dHeading) {
        x += dx;
        y += dy;
        heading = MathUtil.normalizeAngle(heading + dHeading);
    }

    /** A box the robot cannot drive into, in field inches (for example the HIVE frame). */
    public void addObstacle(double minX, double minY, double maxX, double maxY) {
        obstacles.add(new double[] {minX, minY, maxX, maxY});
    }

    @Override
    public void setWheelPowers(double[] powers) {
        wheelPowers = powers.clone();
    }

    public double[] getWheelPowers() {
        return wheelPowers.clone();
    }

    /** Advances the physics by dt seconds. */
    public void step(double dt) {
        double[] clamped = new double[4];
        for (int i = 0; i < 4; i++) {
            clamped[i] = MathUtil.clamp(wheelPowers[i], -1, 1) * (wiredBackwards[i] ? -1 : 1);
        }
        for (int i = 0; i < 4; i++) {
            wheelSpeeds[i] = approach(wheelSpeeds[i], clamped[i] * topSpeed, dt, friction);
        }
        double[] effort = MecanumKinematics.robotEffort(clamped);
        Vector2d push = externalPush.rotate(-heading);
        forwardSpeed = approach(forwardSpeed, (effort[0] + push.x) * topSpeed, dt, friction);
        leftSpeed = approach(leftSpeed, effort[1] * topSpeed * strafeEfficiency + push.y * topSpeed, dt, friction);
        turnRate = approach(turnRate, (effort[2] + externalTurn) * topTurnRate, dt, 0.5);
        double midHeading = heading + turnRate * dt / 2;
        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);
        x += (forwardSpeed * cos - leftSpeed * sin) * dt;
        y += (forwardSpeed * sin + leftSpeed * cos) * dt;
        heading = MathUtil.normalizeAngle(heading + turnRate * dt);
        if (x > blockX) {
            x = blockX;
            forwardSpeed = Math.min(forwardSpeed, 0);
        }
        collide();
        clock.advance(dt);
    }

    /**
     * Keeps the robot out of the walls and obstacles. The robot counts as the box around its
     * square at its current heading; it stops moving into whatever it touches and can slide along it.
     */
    private void collide() {
        double extent = robotHalfSize * (Math.abs(Math.cos(heading)) + Math.abs(Math.sin(heading)));
        if (fieldSize > 0) {
            if (x < extent) {
                x = extent;
                stopMovingAlong(-1, 0);
            } else if (x > fieldSize - extent) {
                x = fieldSize - extent;
                stopMovingAlong(1, 0);
            }
            if (y < extent) {
                y = extent;
                stopMovingAlong(0, -1);
            } else if (y > fieldSize - extent) {
                y = fieldSize - extent;
                stopMovingAlong(0, 1);
            }
        }
        for (double[] box : obstacles) {
            double overlapLeft = x + extent - box[0];
            double overlapRight = box[2] - (x - extent);
            double overlapBottom = y + extent - box[1];
            double overlapTop = box[3] - (y - extent);
            if (overlapLeft <= 0 || overlapRight <= 0 || overlapBottom <= 0 || overlapTop <= 0) {
                continue;
            }
            double smallest = Math.min(Math.min(overlapLeft, overlapRight), Math.min(overlapBottom, overlapTop));
            if (smallest == overlapLeft) {
                x -= overlapLeft;
                stopMovingAlong(1, 0);
            } else if (smallest == overlapRight) {
                x += overlapRight;
                stopMovingAlong(-1, 0);
            } else if (smallest == overlapBottom) {
                y -= overlapBottom;
                stopMovingAlong(0, 1);
            } else {
                y += overlapTop;
                stopMovingAlong(0, -1);
            }
        }
    }

    /** Removes the part of the robot's velocity that points along the field direction (nx, ny). */
    private void stopMovingAlong(double nx, double ny) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double vx = forwardSpeed * cos - leftSpeed * sin;
        double vy = forwardSpeed * sin + leftSpeed * cos;
        double into = vx * nx + vy * ny;
        if (into > 0) {
            vx -= into * nx;
            vy -= into * ny;
            forwardSpeed = vx * cos + vy * sin;
            leftSpeed = -vx * sin + vy * cos;
        }
    }

    private double approach(double speed, double target, double dt, double frictionDeceleration) {
        double next = speed + (target - speed) * dt / responseTime;
        double frictionStep = frictionDeceleration * dt;
        if (Math.abs(next) <= frictionStep) {
            return 0;
        }
        return next - Math.signum(next) * frictionStep;
    }
}
