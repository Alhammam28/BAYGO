package com.baymax.baygo.tuning;

import com.baymax.baygo.drive.Drivetrain;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.Localizer;

import java.util.Locale;

/**
 * Auto-tune for the spot lock (FollowerConstants.lockTranslational and lockHeading), by the relay
 * method: the robot is pushed forward and back with a fixed power around where it stands, then
 * turned left and right. The swing it settles into gives gains measured on this robot instead of
 * the simulation. It only moves a couple of inches and a few degrees, and stops if it goes
 * further than {@link #maxTravel}.
 * <pre>
 * tuner.start(clock.seconds());
 * while (tuner.update(clock.seconds()) is not DONE or FAILED) { ... }
 * double[] translational = tuner.translationalGains();   // {p, i, d}
 * </pre>
 * On the robot: TeamCode "BAYGO 12 - Auto-Tune Lock" (A tunes, results go to the dashboard).
 */
public final class LockAutoTuner {
    public enum Phase {
        IDLE,
        /** Rocking forward and back. */
        TRANSLATION,
        /** Standing still between the two tests. */
        SETTLE,
        /** Turning left and right. */
        HEADING,
        DONE,
        FAILED
    }

    /** Relay power for the forward/back test (fraction of full power). */
    public double drivePower = 0.25;
    /** Relay power for the turning test. */
    public double turnPower = 0.25;
    /** Stop if the robot goes further than this from where it started (inches). */
    public double maxTravel = 10;
    /** Stop if it turns further than this (radians). */
    public double maxTurn = Math.toRadians(45);
    /** Each test gives up after this long (seconds). */
    public double timeout = 12;

    /** Upper limits for the suggestions, in case a measurement went wrong (P; I and D scale with it). */
    public double maxDriveP = 1.5;
    public double maxTurnP = 15;

    private static final double DRIVE_HYSTERESIS = 0.1;
    private static final double TURN_HYSTERESIS = Math.toRadians(0.4);
    private static final int CYCLES = 4;
    private static final double SETTLE_SECONDS = 1.0;

    private final Localizer localizer;
    private final Drivetrain drivetrain;
    private Phase phase = Phase.IDLE;
    private Pose origin = Pose.ZERO;
    private double phaseStart;
    private RelayTuner translation;
    private RelayTuner heading;
    private String message = "";

    public LockAutoTuner(Localizer localizer, Drivetrain drivetrain) {
        this.localizer = localizer;
        this.drivetrain = drivetrain;
    }

    /** Starts the tests from where the robot stands now. */
    public void start(double now) {
        localizer.update();
        origin = localizer.getPose();
        translation = new RelayTuner(0, drivePower, DRIVE_HYSTERESIS, CYCLES);
        heading = new RelayTuner(0, turnPower, TURN_HYSTERESIS, CYCLES);
        phase = Phase.TRANSLATION;
        phaseStart = now;
        message = "rocking forward and back";
    }

    /** One step: reads the localizer, drives the motors. Call every loop. */
    public Phase update(double now) {
        if (phase == Phase.IDLE || phase == Phase.DONE || phase == Phase.FAILED) {
            return phase;
        }
        localizer.update();
        Pose pose = localizer.getPose();
        Vector2d offset = pose.position().minus(origin.position()).rotate(-origin.heading);
        double turned = MathUtil.angleDifference(pose.heading, origin.heading);
        if (offset.norm() > maxTravel || Math.abs(turned) > maxTurn) {
            return fail(String.format(Locale.US, "moved %.1f in / %.0f deg: lower the relay power",
                    offset.norm(), Math.toDegrees(turned)));
        }
        if (now - phaseStart > timeout && phase != Phase.SETTLE) {
            return fail("no steady swing: raise the relay power");
        }
        switch (phase) {
            case TRANSLATION:
                // Rock along the robot's forward axis; small P loops keep it straight and square.
                double forward = translation.update(now - phaseStart, offset.x);
                double sideways = MathUtil.clamp(-0.08 * offset.y, -0.15, 0.15);
                double square = MathUtil.clamp(-1.5 * turned, -0.3, 0.3);
                drivetrain.runFollower(new Vector2d(forward, sideways), Vector2d.ZERO, square, 1);
                if (translation.isDone()) {
                    drivetrain.stop();
                    phase = Phase.SETTLE;
                    phaseStart = now;
                    message = "settling";
                }
                break;
            case SETTLE:
                drivetrain.stop();
                if (now - phaseStart > SETTLE_SECONDS) {
                    localizer.update();
                    origin = new Pose(origin.x, origin.y, localizer.getPose().heading);
                    phase = Phase.HEADING;
                    phaseStart = now;
                    message = "turning left and right";
                }
                break;
            case HEADING:
                double turn = heading.update(now - phaseStart, turned);
                Vector2d hold = offset.times(-0.08);
                drivetrain.runFollower(new Vector2d(MathUtil.clamp(hold.x, -0.15, 0.15), MathUtil.clamp(hold.y, -0.15, 0.15)),
                        Vector2d.ZERO, turn, 1);
                if (heading.isDone()) {
                    drivetrain.stop();
                    phase = gainsValid() ? Phase.DONE : Phase.FAILED;
                    message = phase == Phase.DONE ? summary() : "could not measure the swing: " + summary();
                }
                break;
            default:
                break;
        }
        return phase;
    }

    /** Stops the test (for example the driver pressed B): motors off, phase FAILED. */
    public void cancel() {
        if (phase != Phase.IDLE && phase != Phase.DONE && phase != Phase.FAILED) {
            fail("stopped");
        }
    }

    private Phase fail(String reason) {
        drivetrain.stop();
        phase = Phase.FAILED;
        message = reason;
        return phase;
    }

    private boolean gainsValid() {
        double[] t = translationalGains();
        double[] h = headingGains();
        return t[0] > 0 && h[0] > 0 && !Double.isNaN(t[2]) && !Double.isNaN(h[2]);
    }

    /**
     * {p, i, d} for lockTranslational (power per inch). The lock holds a spot against pushing, so
     * it is stiff: kP = 0.5 Ku, kD = kP Tu / 4, kI = kP / (3 Tu). In simulation this held a
     * pushed robot 3 to 5 times closer than the starting values, with less than half an inch of
     * overshoot.
     */
    public double[] translationalGains() {
        return lockGains(translation, maxDriveP);
    }

    /** {p, i, d} for lockHeading (power per radian), same rule. */
    public double[] headingGains() {
        return lockGains(heading, maxTurnP);
    }

    /** True if a suggestion hit maxDriveP / maxTurnP (the measurement looked too stiff to trust). */
    public boolean wasLimited() {
        return rawP(translation) > maxDriveP || rawP(heading) > maxTurnP;
    }

    private static double rawP(RelayTuner tuner) {
        return tuner == null ? Double.NaN : 0.5 * tuner.ultimateGain();
    }

    private static double[] lockGains(RelayTuner tuner, double maxP) {
        if (tuner == null) {
            return new double[] {Double.NaN, Double.NaN, Double.NaN};
        }
        double tu = tuner.ultimatePeriod();
        double kp = rawP(tuner);
        // Too stiff to trust: scale all three down together so the balance between them stays.
        double scale = kp > maxP ? maxP / kp : 1;
        kp *= scale;
        return new double[] {kp, kp / (3 * tu), kp * tu / 4};
    }

    public Phase getPhase() {
        return phase;
    }

    /** What it is doing, or the result / the reason it stopped. */
    public String getMessage() {
        return message;
    }

    public String summary() {
        if (translation == null || heading == null) {
            return "not run";
        }
        double[] t = translationalGains();
        double[] h = headingGains();
        return String.format(Locale.US, "drive Ku %.3f Tu %.2f s -> P %.3f I %.3f D %.4f | turn Ku %.2f Tu %.2f s -> P %.2f I %.2f D %.3f%s",
                translation.ultimateGain(), translation.ultimatePeriod(), t[0], t[1], t[2],
                heading.ultimateGain(), heading.ultimatePeriod(), h[0], h[1], h[2],
                wasLimited() ? " (limited)" : "");
    }
}
