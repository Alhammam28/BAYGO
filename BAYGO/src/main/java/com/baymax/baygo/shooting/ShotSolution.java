package com.baymax.baygo.shooting;

import com.baymax.baygo.geometry.Vector2d;

import java.util.Locale;

/** Everything needed to take a shot from where the robot is now. Inches, radians and seconds. */
public final class ShotSolution {
    /** Shooter (turret axis) position on the field. */
    public final Vector2d shooterPosition;
    /** The real target. */
    public final FieldTarget target;
    /** Point actually aimed at: the target moved to make up for the robot's motion. */
    public final Vector2d aimPoint;
    /** Horizontal distance from the shooter to the target. */
    public final double distance;
    /** Horizontal distance to the aim point (use this for the flywheel speed). */
    public final double effectiveDistance;
    /** How far the ball must climb from the shooter to the target. */
    public final double heightDifference;
    /** Field direction to aim. */
    public final double fieldAngle;
    /** Aim direction relative to the robot's front: the turret angle (counter-clockwise positive). */
    public final double robotRelativeAngle;
    /** Flywheel speed from the shot table, or NaN when the table is empty. */
    public final double flywheelSpeed;
    /** Estimated flight time used for the motion correction (0 when switched off). */
    public final double flightTime;

    public ShotSolution(Vector2d shooterPosition, FieldTarget target, Vector2d aimPoint, double distance,
                        double effectiveDistance, double heightDifference, double fieldAngle,
                        double robotRelativeAngle, double flywheelSpeed, double flightTime) {
        this.shooterPosition = shooterPosition;
        this.target = target;
        this.aimPoint = aimPoint;
        this.distance = distance;
        this.effectiveDistance = effectiveDistance;
        this.heightDifference = heightDifference;
        this.fieldAngle = fieldAngle;
        this.robotRelativeAngle = robotRelativeAngle;
        this.flywheelSpeed = flywheelSpeed;
        this.flightTime = flightTime;
    }

    public double fieldAngleDegrees() {
        return Math.toDegrees(fieldAngle);
    }

    public double robotRelativeAngleDegrees() {
        return Math.toDegrees(robotRelativeAngle);
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "distance %.1f in, field %.1f deg, turret %.1f deg, speed %.0f",
                distance, fieldAngleDegrees(), robotRelativeAngleDegrees(), flywheelSpeed);
    }
}
