package com.baymax.baygo.shooting;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

/**
 * Turns "robot pose + target" into a shot: distance, aim angles, flywheel speed, and an aim point
 * corrected for robot motion so the robot can shoot while driving.
 */
public class ShotSolver {
    /** Shooter (turret axis) position on the robot: forward and left of the centre of rotation (inches). */
    public Vector2d shooterOffset = Vector2d.ZERO;
    /** Height the ball leaves the shooter (inches). */
    @Tune(help = "Height the ball leaves the shooter (inches)", min = 0, step = 0.25)
    public double launchHeight = 12;
    /** Quick trim on the whole speed table: speed = table value x scale + offset. */
    @Tune(help = "Multiplies every speed from the table", min = 0.5, max = 1.5, step = 0.01)
    public double speedScale = 1.0;
    @Tune(help = "Added to every speed from the table (RPM)", step = 10)
    public double speedOffset = 0;
    /** Distance (inches) to flywheel speed. Fill it with the shot tuner. */
    public final ShotTable speedTable = new ShotTable();
    /** Distance (inches) to flight time (seconds). Empty switches the moving-shot correction off. */
    public final ShotTable flightTimeTable = new ShotTable();

    public ShotSolver shooterOffset(double forward, double left) {
        shooterOffset = new Vector2d(forward, left);
        return this;
    }

    public ShotSolver launchHeight(double inches) {
        launchHeight = inches;
        return this;
    }

    /** Adds a calibration point: at {@code distance} inches the flywheel needs {@code speed}. */
    public ShotSolver speed(double distance, double speed) {
        speedTable.add(distance, speed);
        return this;
    }

    /** Adds a flight-time point for shooting while moving. */
    public ShotSolver flightTime(double distance, double seconds) {
        flightTimeTable.add(distance, seconds);
        return this;
    }

    public ShotSolution solve(Pose robot, FieldTarget target) {
        return solve(robot, Pose.ZERO, target);
    }

    /** @param fieldVelocity robot velocity on the field (in/s and rad/s), from the follower */
    public ShotSolution solve(Pose robot, Pose fieldVelocity, FieldTarget target) {
        Vector2d arm = shooterOffset.rotate(robot.heading);
        Vector2d shooter = robot.position().plus(arm);
        Vector2d shooterVelocity = new Vector2d(
                fieldVelocity.x - fieldVelocity.heading * arm.y,
                fieldVelocity.y + fieldVelocity.heading * arm.x);
        Vector2d targetPoint = target.position();
        Vector2d aimPoint = targetPoint;
        double flightTime = 0;
        if (!flightTimeTable.isEmpty()) {
            for (int iteration = 0; iteration < 3; iteration++) {
                flightTime = flightTimeTable.get(shooter.distanceTo(aimPoint));
                aimPoint = targetPoint.minus(shooterVelocity.times(flightTime));
            }
        }
        double fieldAngle = shooter.angleTo(aimPoint);
        double effectiveDistance = shooter.distanceTo(aimPoint);
        return new ShotSolution(
                shooter, target, aimPoint, shooter.distanceTo(targetPoint), effectiveDistance,
                target.height - launchHeight, fieldAngle,
                MathUtil.normalizeAngle(fieldAngle - robot.heading),
                speedTable.get(effectiveDistance) * speedScale + speedOffset, flightTime);
    }
}
