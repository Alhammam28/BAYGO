package com.baymax.baygo.follower;

import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.dashboard.Tune;

/**
 * Tuning values for the {@link Follower}. Inches, radians and seconds. Fields are public so the
 * tuning OpModes can change them while the robot runs.
 */
public class FollowerConstants {
    /** Pulls the robot back onto the path. Input: inches off the path. */
    public final PIDFCoefficients translational = new PIDFCoefficients(0.12, 0, 0.008, 0.04);
    /** Turns the robot to its target heading. Input: radians of heading error. */
    public final PIDFCoefficients heading = new PIDFCoefficients(1.2, 0, 0.06, 0.02);
    /** Drives along the path. Input: distance left minus the distance needed to brake (inches). */
    public final PIDFCoefficients drive = new PIDFCoefficients(0.03, 0, 0, 0.05);
    /**
     * Holds a locked spot ({@link Follower#lock}, the TeleOp spot buttons). Stiffer than
     * translational, with I so a robot that keeps pushing is pushed back to the spot. Input: inches.
     */
    public final PIDFCoefficients lockTranslational = new PIDFCoefficients(0.2, 0.1, 0.02, 0.05);
    /** Holds the heading of a locked spot. Input: radians. */
    public final PIDFCoefficients lockHeading = new PIDFCoefficients(2.0, 0.2, 0.15, 0.03);

    /**
     * Two-stage PIDF (Pedro's "secondary" PIDF): with this on, the fine gains below take over when
     * the error is small (fineTranslationalBelow, fineHeadingBelow, fineDriveBelow), so the big
     * gains move the robot and the fine ones finish precisely without overshooting.
     */
    @Tune(help = "Fine PIDFs take over near the target (two-stage, like Pedro's secondary PIDF)")
    public boolean useFinePIDF = false;
    /** Fine translational gains (inches). */
    public final PIDFCoefficients translationalFine = new PIDFCoefficients(0.25, 0, 0.015, 0.05);
    /** Fine heading gains (radians). */
    public final PIDFCoefficients headingFine = new PIDFCoefficients(2.0, 0, 0.1, 0.03);
    /** Fine drive gains (inches). */
    public final PIDFCoefficients driveFine = new PIDFCoefficients(0.05, 0, 0, 0.05);
    @Tune(min = 0, step = 0.25, help = "Fine translational PIDF below this error (in)")
    public double fineTranslationalBelow = 2;
    @Tune(degrees = true, min = 0, step = 1, help = "Fine heading PIDF below this error")
    public double fineHeadingBelow = Math.toRadians(8);
    @Tune(min = 0, step = 0.5, help = "Fine drive PIDF below this distance (in)")
    public double fineDriveBelow = 6;

    /** How hard the robot slows down by itself at zero power in brake mode (in/s^2). Braking tuner. */
    @Tune(help = "How hard the robot brakes by itself (in/s^2), from the Braking Tuner", min = 1, step = 2)
    public double brakingDeceleration = 60;
    /** Plan stops as if braking were this many times stronger; reverse power makes up the rest. */
    @Tune(help = "Plan stops as if braking were this many times stronger", min = 0.5, max = 6, step = 0.1)
    public double brakingStrength = 2.0;
    /** Forward top speed at full power (in/s). Velocity tuner. Used to slow down for corners. */
    @Tune(help = "Forward top speed at full power (in/s), from the Velocity Tuner", min = 1, step = 1)
    public double maxVelocity = 60;
    /** Extra power toward the inside of curves, per in/s^2 of centripetal acceleration. */
    @Tune(help = "Extra power toward the inside of curves", min = 0, step = 0.0005)
    public double centripetalScaling = 0.004;
    /** Slow down before sharp corners between the paths of a chain. */
    public boolean slowDownForCorners = true;
    /** Overall power limit for path following (0 to 1). */
    @Tune(help = "Power limit while following paths", min = 0, max = 1, step = 0.05)
    public double maxPower = 1.0;
    /**
     * Speed-up limit for every path (in/s^2): the drive power grows at most this fast, for gentle
     * starts (less wheel slip, game pieces stay put). 0 = as fast as the motors allow. A path can
     * set its own with PathBuilder.maxAcceleration(...). Braking is never limited by it.
     */
    @Tune(help = "Speed-up limit for paths (in/s^2). 0 = no limit", min = 0, max = 600, step = 10)
    public double maxAcceleration = 0;
    /** Power limit while holding a locked spot (0 to 1): 1 pushes back as hard as the motors can. */
    @Tune(help = "Power limit while locked on a spot", min = 0, max = 1, step = 0.05)
    public double lockMaxPower = 1.0;

    /** A chain is finished when the robot is this close to its end pose and nearly still. */
    @Tune(help = "Done when this close to the end (inches)", min = 0, step = 0.05)
    public double endPositionTolerance = 0.75;
    @Tune(degrees = true, help = "Done when the heading is this close", min = 0, step = 0.5)
    public double endHeadingTolerance = Math.toRadians(2);
    @Tune(help = "...and slower than this (in/s)", min = 0, step = 0.25)
    public double endVelocityTolerance = 2.0;
    /** ...or when it has stopped making progress near the end for this long (seconds). */
    @Tune(help = "Give up on the last inch after this long (s)", min = 0, step = 0.05)
    public double endTimeout = 0.5;
    /** Path parameter at which the end of a path counts as reached. */
    @Tune(help = "Path parameter that counts as the end", min = 0.9, max = 1, step = 0.001)
    public double endT = 0.995;

    /**
     * If the robot makes less than an inch of progress for this long while following (blocked by
     * another robot, for example), the follower gives up on the path and holds where it is, so an
     * autonomous never hangs. 0 turns this off.
     */
    @Tune(help = "Blocked this long: give up the path and hold (s). 0 = off", min = 0, step = 0.1)
    public double stuckTimeout = 1.5;
    /** turnTo() gives up after this long (seconds). */
    @Tune(help = "turnTo() gives up after this long (s)", min = 0, step = 0.1)
    public double maxTurnTime = 3.0;

    /** TeleOp heading hold waits this long after the turn stick is released before locking on. */
    @Tune(help = "TeleOp heading hold locks on this long after turning stops (s)", min = 0, step = 0.05)
    public double headingHoldDelay = 0.25;
    /**
     * TeleOp: letting go of the turn stick brakes the spin this hard (power per rad/s) before
     * heading hold locks on, so the robot stops turning where the driver let go. 0 = coast.
     */
    @Tune(help = "Letting go of the turn stick brakes the spin (power per rad/s). 0 = coast", min = 0, max = 1, step = 0.05)
    public double turnBrake = 0.4;
    /** Turn stick values smaller than this count as "not turning". */
    @Tune(help = "Turn stick below this counts as not turning", min = 0, max = 0.5, step = 0.01)
    public double turnDeadband = 0.03;

    public FollowerConstants translationalPIDF(double p, double i, double d, double f) {
        translational.set(p, i, d, f);
        return this;
    }

    public FollowerConstants headingPIDF(double p, double i, double d, double f) {
        heading.set(p, i, d, f);
        return this;
    }

    public FollowerConstants drivePIDF(double p, double i, double d, double f) {
        drive.set(p, i, d, f);
        return this;
    }

    public FollowerConstants lockTranslationalPIDF(double p, double i, double d, double f) {
        lockTranslational.set(p, i, d, f);
        return this;
    }

    public FollowerConstants lockHeadingPIDF(double p, double i, double d, double f) {
        lockHeading.set(p, i, d, f);
        return this;
    }

    /** Two-stage PIDF: fine gains near the target. */
    public FollowerConstants useFinePIDF(boolean use) {
        useFinePIDF = use;
        return this;
    }

    public FollowerConstants fineTranslationalPIDF(double p, double i, double d, double f) {
        translationalFine.set(p, i, d, f);
        return this;
    }

    public FollowerConstants fineHeadingPIDF(double p, double i, double d, double f) {
        headingFine.set(p, i, d, f);
        return this;
    }

    public FollowerConstants fineDrivePIDF(double p, double i, double d, double f) {
        driveFine.set(p, i, d, f);
        return this;
    }

    /** Errors below which the fine PIDFs take over: inches, degrees, inches. */
    public FollowerConstants fineBelow(double translationalInches, double headingDegrees, double driveInches) {
        fineTranslationalBelow = translationalInches;
        fineHeadingBelow = Math.toRadians(headingDegrees);
        fineDriveBelow = driveInches;
        return this;
    }

    public FollowerConstants lockMaxPower(double power) {
        lockMaxPower = power;
        return this;
    }

    public FollowerConstants maxAcceleration(double inchesPerSecondSquared) {
        maxAcceleration = inchesPerSecondSquared;
        return this;
    }

    public FollowerConstants brakingDeceleration(double inchesPerSecondSquared) {
        brakingDeceleration = inchesPerSecondSquared;
        return this;
    }

    public FollowerConstants brakingStrength(double strength) {
        brakingStrength = strength;
        return this;
    }

    public FollowerConstants maxVelocity(double inchesPerSecond) {
        maxVelocity = inchesPerSecond;
        return this;
    }

    public FollowerConstants centripetalScaling(double scaling) {
        centripetalScaling = scaling;
        return this;
    }

    public FollowerConstants slowDownForCorners(boolean enabled) {
        slowDownForCorners = enabled;
        return this;
    }

    public FollowerConstants maxPower(double power) {
        maxPower = power;
        return this;
    }

    public FollowerConstants endTolerances(double positionInches, double headingRadians, double velocityInchesPerSecond) {
        endPositionTolerance = positionInches;
        endHeadingTolerance = headingRadians;
        endVelocityTolerance = velocityInchesPerSecond;
        return this;
    }

    public FollowerConstants endTimeout(double seconds) {
        endTimeout = seconds;
        return this;
    }

    public FollowerConstants stuckTimeout(double seconds) {
        stuckTimeout = seconds;
        return this;
    }

    public FollowerConstants headingHoldDelay(double seconds) {
        headingHoldDelay = seconds;
        return this;
    }
}
