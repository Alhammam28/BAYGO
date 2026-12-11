package com.baymax.baygo.robot;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;

import java.util.Locale;

/**
 * Wheel slip and traction control. The drive motor encoders say how fast the wheels turn; the
 * odometry says how fast the robot really moves. Wheels turning much faster than the robot moves
 * means they spin on the mat: pushing another robot or a wall, or a start that is too hard. A
 * spinning wheel pushes less than a gripping one, so the detector can ease the drive power a little
 * until the wheels grip again, then give full power back.
 * <p>
 * It learns how wheel speed compares with odometry speed while the robot drives freely (wheel
 * size, roller losses, slower strafing), so a slightly wrong wheel diameter is not taken for slip.
 * It says nothing until it has learned that (about half a second of steady driving). What it
 * learned is kept until the robot restarts, so TeleOp starts where autonomous left off. Only
 * driving counts: spinning in place is not checked.
 * <pre>
 * slip.update(drivetrain.getWheelSpeeds(), follower.getVelocity(), follower.getPose().heading, time);
 * drivetrain.setPowerScale(slip.getPowerScale());
 * </pre>
 * BaygoRobot does this every loop when the drivetrain can read its wheels.
 */
public class SlipDetector {
    /** Settings. Dashboard: "Controls/slip". */
    public static class Settings {
        @Tune(help = "Watch the wheels for slip (needs the drive encoders plugged in, Drive/motorModel, Drive/wheelDiameter and bulk reads)")
        public boolean enabled = true;
        @Tune(help = "Traction control: ease the drive power while the wheels slip, so they grip again")
        public boolean easePower = true;
        @Tune(min = 0.3, max = 1, step = 0.05, help = "Lowest drive power while easing (1 = never ease)")
        public double minPowerScale = 0.7;
        @Tune(min = 0.1, max = 0.9, step = 0.05, help = "Slipping: the robot moves this share slower than its wheels turn...")
        public double slipShare = 0.35;
        @Tune(min = 2, max = 30, step = 1, help = "...and at least this much slower (in/s)...")
        public double slipSpeed = 8;
        @Tune(min = 0.02, max = 1, step = 0.01, help = "...for this long (s)")
        public double slipTime = 0.15;
        @Tune(min = 0.5, max = 10, step = 0.5, help = "How fast the power eases while slipping (per second)")
        public double easeRate = 3;
        @Tune(min = 0.1, max = 5, step = 0.1, help = "How fast full power comes back once the wheels grip (per second)")
        public double recoverRate = 1;
    }

    /** Steady samples needed before the detector trusts what it learned. */
    public static final int SAMPLES_NEEDED = 25;
    /** Learning needs the wheels this fast (in/s), the robot this fast and no hard speed change (in/s^2). */
    private static final double LEARN_WHEEL_SPEED = 12;
    private static final double LEARN_ROBOT_SPEED = 8;
    private static final double LEARN_MAX_ACCELERATION = 40;
    private static final double LEARN_MAX_TURN_RATE = 1.0;
    /** A sample counts for one direction when it is this many times bigger than the other. */
    private static final double DOMINANT = 3;
    /** Robot speed / wheel speed outside this range is not believed. */
    private static final double MIN_RATIO = 0.3;
    private static final double MAX_RATIO = 3;
    /** After the first samples, each new one moves what was learned by this much. */
    private static final double LEARN_RATE = 0.02;
    /** Strafing is guessed as this share of forward until it has samples of its own. */
    private static final double STRAFE_GUESS = 0.85;
    /** Slip that comes back within this long is the same slip (one Ow, not ten). */
    private static final double SAME_EPISODE = 1.0;
    /** "Slipping" while cruising fast and steady this long is a changed wheel setting: learn again. */
    private static final double RELEARN_TIME = 2.0;
    private static final double RELEARN_ROBOT_SPEED = 15;
    /** The robot moves this fast for this long while every wheel reads about 0: encoders not plugged in. */
    private static final double SILENT_ROBOT_SPEED = 15;
    private static final double SILENT_TIME = 1.0;

    /** What was learned last {forward ratio, samples, strafe ratio, samples}, kept until the robot restarts. */
    private static double[] remembered;

    private final Settings settings;
    private double forwardRatio = 1;
    private double strafeRatio = STRAFE_GUESS;
    private int forwardSamples;
    private int strafeSamples;
    private int relearned;

    private double lastTime = Double.NaN;
    private double lastWheelSpeed = Double.NaN;
    private double expectedSpeed;
    private double robotSpeed;
    private double slip;
    private double slipShare;
    private boolean slipping;
    private double slipSince = Double.NaN;
    private double lastSlipEnd = Double.NEGATIVE_INFINITY;
    private int episodes;
    private double powerScale = 1;
    private double steadySlipTime;
    private double silentTime;
    private String status = "off";

    public SlipDetector() {
        this(new Settings());
    }

    public SlipDetector(Settings settings) {
        this.settings = settings == null ? new Settings() : settings;
        double[] memory = remembered;
        if (memory != null) {
            forwardRatio = memory[0];
            forwardSamples = (int) memory[1];
            strafeRatio = memory[2];
            strafeSamples = (int) memory[3];
        }
    }

    /** Forgets what every detector learned (for example after changing the wheels). */
    public static void forgetLearned() {
        remembered = null;
    }

    /**
     * Call once per loop.
     *
     * @param wheels        wheel surface speeds (in/s) {front left, back left, front right, back right},
     *                      null when unknown
     * @param fieldVelocity odometry velocity, field frame (in/s and rad/s)
     * @param heading       robot heading (rad)
     * @param time          seconds
     */
    public void update(double[] wheels, Pose fieldVelocity, double heading, double time) {
        double dt = Double.isNaN(lastTime) ? 0 : MathUtil.clamp(time - lastTime, 0, 0.1);
        lastTime = time;
        if (!settings.enabled || wheels == null || wheels.length < 4 || fieldVelocity == null) {
            idle(settings.enabled ? "no wheel speeds: needs Drive/motorModel, Drive/wheelDiameter and bulk reads" : "off");
            return;
        }
        double forwardWheels = (wheels[0] + wheels[1] + wheels[2] + wheels[3]) / 4;
        double leftWheels = (-wheels[0] + wheels[1] + wheels[2] - wheels[3]) / 4;
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double forwardRobot = fieldVelocity.x * cos + fieldVelocity.y * sin;
        double leftRobot = -fieldVelocity.x * sin + fieldVelocity.y * cos;
        double wheelSpeed = Math.hypot(forwardWheels, leftWheels);
        robotSpeed = Math.hypot(forwardRobot, leftRobot);
        double acceleration = Double.isNaN(lastWheelSpeed) || dt <= 0
                ? Double.POSITIVE_INFINITY : Math.abs(wheelSpeed - lastWheelSpeed) / dt;
        lastWheelSpeed = wheelSpeed;
        boolean steady = wheelSpeed >= LEARN_WHEEL_SPEED && robotSpeed >= LEARN_ROBOT_SPEED
                && acceleration <= LEARN_MAX_ACCELERATION && Math.abs(fieldVelocity.heading) <= LEARN_MAX_TURN_RATE;

        if (robotSpeed > SILENT_ROBOT_SPEED && wheelSpeed < 1) {
            silentTime += dt;
        } else if (wheelSpeed > 3) {
            silentTime = 0;
        }
        if (steady && slipping && robotSpeed > RELEARN_ROBOT_SPEED) {
            steadySlipTime += dt;
            if (steadySlipTime > RELEARN_TIME) {
                relearn();
            }
        } else if (!slipping) {
            steadySlipTime = 0;
        }
        if (steady && !slipping) {
            learn(forwardWheels, leftWheels, forwardRobot, leftRobot);
        }

        // Where the wheels would take the robot if they gripped, and how much slower it really goes that way.
        double expectedForward = forwardWheels * forwardRatio;
        double expectedLeft = leftWheels * strafeRatio();
        expectedSpeed = Math.hypot(expectedForward, expectedLeft);
        if (expectedSpeed > 1e-6) {
            double along = (forwardRobot * expectedForward + leftRobot * expectedLeft) / expectedSpeed;
            slip = Math.max(0, expectedSpeed - along);
            slipShare = slip / expectedSpeed;
        } else {
            slip = 0;
            slipShare = 0;
        }

        boolean overLimits = isLearned() && expectedSpeed > settings.slipSpeed
                && slip > settings.slipSpeed && slipShare > settings.slipShare;
        if (slipping) {
            if (slip < settings.slipSpeed / 2 || slipShare < settings.slipShare / 2) {
                slipping = false;
                lastSlipEnd = time;
                slipSince = Double.NaN;
            }
        } else if (overLimits) {
            if (Double.isNaN(slipSince)) {
                slipSince = time;
            }
            if (time - slipSince >= settings.slipTime) {
                slipping = true;
                if (time - lastSlipEnd > SAME_EPISODE) {
                    episodes++;
                }
            }
        } else {
            slipSince = Double.NaN;
        }
        ease(dt);

        if (silentTime > SILENT_TIME) {
            status = "the wheel encoders read 0 while the robot moves: plug in the drive encoder cables";
        } else if (!isLearned()) {
            status = "learning the wheels: drive straight for a moment";
        } else if (slipping) {
            status = String.format(Locale.US, "SLIPPING: wheels %.0f in/s faster than the robot", slip);
        } else {
            status = "grip OK";
        }
    }

    /**
     * The robot is holding a spot (spot lock or the KARATE stance): pushing back against a
     * defender is the lock's job, so no slip is counted and full power stays. Call instead of
     * {@link #update} while holding.
     */
    public void pause(String why, double time) {
        lastTime = time;
        if (slipping) {
            lastSlipEnd = time;
        }
        idle(why);
    }

    private void idle(String why) {
        slipping = false;
        slipSince = Double.NaN;
        slip = 0;
        slipShare = 0;
        expectedSpeed = 0;
        lastWheelSpeed = Double.NaN;
        powerScale = 1;
        status = why;
    }

    private void learn(double forwardWheels, double leftWheels, double forwardRobot, double leftRobot) {
        if (Math.abs(forwardWheels) > DOMINANT * Math.abs(leftWheels)) {
            double ratio = forwardRobot / forwardWheels;
            if (ratio >= MIN_RATIO && ratio <= MAX_RATIO) {
                forwardSamples++;
                forwardRatio = blend(forwardRatio, ratio, forwardSamples);
                remember();
            }
        } else if (Math.abs(leftWheels) > DOMINANT * Math.abs(forwardWheels)) {
            double ratio = leftRobot / leftWheels;
            if (ratio >= MIN_RATIO && ratio <= MAX_RATIO) {
                strafeSamples++;
                strafeRatio = blend(strafeRatio, ratio, strafeSamples);
                remember();
            }
        }
    }

    /** The plain average of the first samples, then a slow moving average. */
    private static double blend(double learned, double sample, int samples) {
        double weight = samples <= SAMPLES_NEEDED ? 1.0 / samples : LEARN_RATE;
        return learned + (sample - learned) * weight;
    }

    private void remember() {
        remembered = new double[] {forwardRatio, forwardSamples, strafeRatio, strafeSamples};
    }

    private void relearn() {
        forwardRatio = 1;
        strafeRatio = STRAFE_GUESS;
        forwardSamples = 0;
        strafeSamples = 0;
        slipping = false;
        slipSince = Double.NaN;
        steadySlipTime = 0;
        relearned++;
        remembered = null;
    }

    private void ease(double dt) {
        if (!settings.easePower) {
            powerScale = 1;
        } else if (slipping) {
            powerScale = Math.max(MathUtil.clamp(settings.minPowerScale, 0, 1), powerScale - settings.easeRate * dt);
        } else {
            powerScale = Math.min(1, powerScale + settings.recoverRate * dt);
        }
    }

    private double strafeRatio() {
        return strafeSamples >= SAMPLES_NEEDED ? strafeRatio : forwardRatio * STRAFE_GUESS;
    }

    /** True once it has learned the wheels (it reports no slip before that). */
    public boolean isLearned() {
        return forwardSamples >= SAMPLES_NEEDED;
    }

    public boolean isSlipping() {
        return slipping;
    }

    /** How much slower the robot moves than its wheels would take it (in/s). */
    public double getSlip() {
        return slip;
    }

    /** {@link #getSlip()} as a share of the speed the wheels would give (0 to 1 or more). */
    public double getSlipShare() {
        return slipShare;
    }

    /** Robot speed the wheels would give if they gripped (in/s). */
    public double getExpectedSpeed() {
        return expectedSpeed;
    }

    /** Robot speed from the odometry (in/s). */
    public double getRobotSpeed() {
        return robotSpeed;
    }

    /** Separate slips so far (a slip that comes back within a second is the same one). */
    public int getEpisodes() {
        return episodes;
    }

    /** Drive power multiplier: 1, or less while the wheels slip (traction control). */
    public double getPowerScale() {
        return powerScale;
    }

    /** Robot forward speed / wheel forward speed, as learned (1 = the wheels are set up right). */
    public double getForwardRatio() {
        return forwardRatio;
    }

    /** Robot strafe speed / wheel strafe speed, as learned (or guessed until learned). */
    public double getStrafeRatio() {
        return strafeRatio();
    }

    /** Times it started learning again because the wheel settings seemed to change. */
    public int getRelearned() {
        return relearned;
    }

    /** "grip OK", "SLIPPING: ...", "learning the wheels: ...", or why it is not watching. */
    public String getStatus() {
        return status;
    }

    public Settings getSettings() {
        return settings;
    }
}
