package com.baymax.baygo.robot;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.teleop.GamepadButton;

import java.util.Locale;

/**
 * TeleOp "go there and lock". A spot button drives the robot by itself to a spot, heading
 * included, and then locks it there: if another robot shoves it, it pushes straight back. While
 * it runs the sticks do nothing (unless {@link Settings#sticksCancel}); every other button keeps
 * working, so the drivers can shoot, intake and so on. Press the same button again to get the
 * robot back; another spot button goes straight to its own spot.
 *
 * <p>Buttons, spots, speed and acceleration: {@link Settings} (DriverControls.lock, dashboard group
 * "Controls/lock"). How hard the lock holds: FollowerConstants.lockTranslational, lockHeading and
 * lockMaxPower (dashboard group "Follower").
 */
public class SpotLock {
    /** Where a spot button goes. */
    public enum Spot {
        /** In front of the CELL worth scoring in (DriverControls.shotDistance and shotSideways). */
        SHOOTING,
        /** Partly inside your LOADING ZONE (BioBuzz.SPOTS park spot). */
        PARK,
        /** The wall FLOWER pickup (BioBuzz.SPOTS). */
        WALL_FLOWER,
        /** The far FLOWER pickup (BioBuzz.SPOTS). */
        FAR_FLOWER,
        /** The button's own x, y and heading. */
        FIXED,
        /** Right where the robot is: lock in place, for example against defense while shooting. */
        HERE
    }

    public enum State {
        /** Normal driving. */
        OFF,
        /** Driving to the spot by itself. */
        GOING,
        /** On the spot and holding it. */
        LOCKED,
        /** Blocked on the way (another robot?): holding where it is, trying again soon. */
        BLOCKED
    }

    /** One spot button. */
    public static class Slot {
        @Tune(help = "Use this spot button")
        public boolean enabled;
        @Tune(help = "1 = driver (gamepad1), 2 = operator (gamepad2)", min = 1, max = 2, step = 1)
        public int gamepad = 1;
        @Tune(help = "The button. Press it again to give the robot back")
        public GamepadButton button = GamepadButton.NONE;
        @Tune(help = "Where it goes (FIXED: x, y and heading below)")
        public Spot spot = Spot.FIXED;
        @Tune(help = "FIXED spot x (inches, written for RED)", min = 0, max = 144, step = 0.5)
        public double x = 36;
        @Tune(help = "FIXED spot y (inches, written for RED)", min = 0, max = 144, step = 0.5)
        public double y = 36;
        @Tune(degrees = true, help = "FIXED spot heading (written for RED)", step = 5)
        public double heading;
        @Tune(help = "FIXED spot is written for RED: turn it 180 degrees for BLUE")
        public boolean mirrorForBlue = true;

        public Slot() {
        }

        public Slot(boolean enabled, int gamepad, GamepadButton button, Spot spot) {
            this.enabled = enabled;
            this.gamepad = gamepad;
            this.button = button;
            this.spot = spot;
        }

        public Slot enabled(boolean on) {
            enabled = on;
            return this;
        }

        /** Which gamepad (1 or 2) and button. */
        public Slot button(int gamepadNumber, GamepadButton gamepadButton) {
            gamepad = gamepadNumber;
            button = gamepadButton;
            return this;
        }

        public Slot spot(Spot where) {
            spot = where;
            return this;
        }

        /** A FIXED spot written for RED: inches and degrees (blue is turned 180 degrees). */
        public Slot fixed(double spotX, double spotY, double headingDegrees) {
            spot = Spot.FIXED;
            x = spotX;
            y = spotY;
            heading = Math.toRadians(headingDegrees);
            return this;
        }

        /** Enabled, on gamepad 1 or 2, with a real button. */
        public boolean isUsable() {
            return enabled && (gamepad == 1 || gamepad == 2) && button != null && button != GamepadButton.NONE;
        }

        /** "A" on gamepad1, "gamepad2 A" on gamepad2. */
        public String buttonName() {
            String name = button == null ? "none" : button.label();
            return gamepad == 1 ? name : "gamepad" + gamepad + " " + name;
        }
    }

    /** Everything about the spot buttons, tunable from the dashboard ("Controls/lock"). */
    public static class Settings {
        /** How many spot buttons there are. */
        public static final int SLOTS = 4;

        /** gamepad1 A: the shooting spot. */
        public final Slot slot1 = new Slot(true, 1, GamepadButton.A, Spot.SHOOTING);
        /** gamepad1 B: PARK. */
        public final Slot slot2 = new Slot(true, 1, GamepadButton.B, Spot.PARK);
        /** gamepad1 R3 (press the right stick down): lock right here. */
        public final Slot slot3 = new Slot(true, 1, GamepadButton.RIGHT_STICK_BUTTON, Spot.HERE);
        /** gamepad1 L3: the wall FLOWER (off until enabled). */
        public final Slot slot4 = new Slot(false, 1, GamepadButton.LEFT_STICK_BUTTON, Spot.WALL_FLOWER);

        @Tune(help = "Top speed on the way to a spot (in/s). 0 = full speed", min = 0, max = 120, step = 5)
        public double maxSpeed = 60;
        @Tune(help = "Speed-up limit on the way (in/s^2). 0 = as fast as the motors can", min = 0, max = 600, step = 10)
        public double acceleration = 150;
        @Tune(help = "Slow-down into the spot (in/s^2). 0 = the Follower braking settings", min = 0, max = 600, step = 10)
        public double deceleration = 0;
        @Tune(help = "Drive around the HIVE frame (false: straight line)")
        public boolean avoidHive = true;
        @Tune(help = "Lock on the spot (false: give the sticks back on arrival)")
        public boolean lockOnArrival = true;
        @Tune(help = "The lock takes over this close to the spot (inches): it pulls the last bit in. 0 = when the path ends",
                min = 0, max = 12, step = 0.5)
        public double lockWithin = 3;
        @Tune(help = "Moving a stick gives the robot back (false: only the button does)")
        public boolean sticksCancel = false;
        @Tune(help = "Blocked on the way: try again after this long (s). 0 = lock where it stopped",
                min = 0, max = 10, step = 0.25)
        public double retryAfter = 1.0;
        @Tune(help = "Rumble the gamepad when the robot locks")
        public boolean rumble = true;
        @Tune(help = "Hold this and press a spot button: that spot becomes FIXED right where the robot is (saved on the robot)")
        public GamepadButton teachButton = GamepadButton.LEFT_BUMPER;

        /** Spot button 0 to 3 (slot1 to slot4). */
        public Slot slot(int index) {
            switch (index) {
                case 0:
                    return slot1;
                case 1:
                    return slot2;
                case 2:
                    return slot3;
                case 3:
                    return slot4;
                default:
                    throw new IllegalArgumentException("spot button " + index + ": use 0 to " + (SLOTS - 1));
            }
        }

        /**
         * @param maxSpeedInchesPerSecond top speed on the way, 0 = full speed
         * @param accelerationInchesPerSecondSquared speed-up limit, 0 = none
         * @param decelerationInchesPerSecondSquared slow-down into the spot, 0 = Follower braking
         */
        public Settings driving(double maxSpeedInchesPerSecond, double accelerationInchesPerSecondSquared,
                                double decelerationInchesPerSecondSquared) {
            maxSpeed = maxSpeedInchesPerSecond;
            acceleration = accelerationInchesPerSecondSquared;
            deceleration = decelerationInchesPerSecondSquared;
            return this;
        }

        public Settings sticksCancel(boolean cancel) {
            sticksCancel = cancel;
            return this;
        }

        public Settings avoidHive(boolean avoid) {
            avoidHive = avoid;
            return this;
        }

        public Settings retryAfter(double seconds) {
            retryAfter = seconds;
            return this;
        }
    }

    /** Plans the way to a spot, for example around the HIVE frame. */
    public interface Router {
        PathChain route(Pose from, Pose to);
    }

    /** Closer than this (inches) and nearly facing the right way: lock straight away, no path. */
    private static final double LOCK_DIRECTLY_DISTANCE = 2.0;
    private static final double LOCK_DIRECTLY_TURN = Math.toRadians(20);
    /** The lock takes over near the spot only when the heading is this close too. */
    private static final double LOCK_WITHIN_TURN = Math.toRadians(15);

    private final Follower follower;
    private final Settings settings;
    private Router router;

    private State state = State.OFF;
    private int activeSlot = -1;
    private Pose target;
    private Pose holding;
    private int commandId = Integer.MIN_VALUE;
    private double blockedSince;
    private boolean justLocked;
    private int attempts;

    public SpotLock(Follower follower, Settings settings) {
        this.follower = follower;
        this.settings = settings;
    }

    /** How to get to a spot when {@link Settings#avoidHive} is on (BaygoRobot: around the HIVE frame). */
    public SpotLock setRouter(Router spotRouter) {
        router = spotRouter;
        return this;
    }

    // ---------------------------------------------------------------- commands

    /**
     * A spot button was pressed: go to {@code spot} and lock there, or give the robot back when this
     * button's spot is the one running.
     */
    public void press(int slot, Pose spot) {
        if (state != State.OFF && slot == activeSlot) {
            release();
        } else {
            goTo(slot, spot);
        }
    }

    /** Drives to {@code spot} by itself and locks there. {@code slot} names the button (-1: from code). */
    public void goTo(int slot, Pose spot) {
        activeSlot = slot;
        target = spot;
        attempts = 0;
        startDriving();
    }

    /** Gives the robot back to the driver (TeleOp driving again). */
    public void release() {
        if (state == State.OFF) {
            return;
        }
        clear();
        follower.startTeleOpDrive();
    }

    /** Forgets the spot without touching the follower (another command has taken over). */
    public void clear() {
        state = State.OFF;
        activeSlot = -1;
        target = null;
        holding = null;
    }

    /** Call every loop, right after follower.update(). */
    public void update() {
        justLocked = false;
        if (state == State.OFF) {
            return;
        }
        if (follower.getCommandId() != commandId) {
            // Something else drives the robot now (a TeleOp drive call, another path...).
            clear();
            return;
        }
        if (state == State.GOING && !follower.isBusy()) {
            if (follower.wasStuck()) {
                blocked();
            } else if (settings.lockOnArrival) {
                lock(target);
            } else {
                release();
            }
        } else if (state == State.GOING && settings.lockOnArrival && closeEnoughToLock()) {
            lock(target);
        } else if (state == State.BLOCKED && settings.retryAfter > 0
                && follower.getClock().seconds() - blockedSince >= settings.retryAfter) {
            startDriving();
        }
    }

    private void startDriving() {
        Pose pose = follower.getPose();
        double distance = pose.distanceTo(target);
        double turn = Math.abs(MathUtil.angleDifference(target.heading, pose.heading));
        attempts++;
        if (distance < LOCK_DIRECTLY_DISTANCE && turn < LOCK_DIRECTLY_TURN) {
            lock(target);
            return;
        }
        if (distance < LOCK_DIRECTLY_DISTANCE) {
            follower.turnTo(target.heading);
        } else {
            follower.followPath(pathTo(pose, target), powerLimit(), true);
        }
        commandId = follower.getCommandId();
        holding = null;
        state = State.GOING;
    }

    /** Near the spot and nearly facing its heading: the stiffer lock finishes the job faster than the path end. */
    private boolean closeEnoughToLock() {
        Pose pose = follower.getPose();
        return settings.lockWithin > 0
                && pose.distanceTo(target) < settings.lockWithin
                && Math.abs(MathUtil.angleDifference(target.heading, pose.heading)) < LOCK_WITHIN_TURN;
    }

    private void blocked() {
        Pose here = follower.getPose();
        if (settings.retryAfter > 0) {
            follower.lock(here);
            commandId = follower.getCommandId();
            holding = here;
            blockedSince = follower.getClock().seconds();
            state = State.BLOCKED;
        } else {
            lock(here);
        }
    }

    private void lock(Pose where) {
        follower.lock(where);
        commandId = follower.getCommandId();
        holding = where;
        state = State.LOCKED;
        justLocked = true;
    }

    /** The way to a spot, with this button's top speed, speed-up and slow-down applied. */
    public PathChain pathTo(Pose from, Pose to) {
        PathChain chain = settings.avoidHive && router != null
                ? router.route(from, to)
                : new PathBuilder(from).lineTo(to).build();
        FollowerConstants constants = follower.getConstants();
        double acceleration = settings.acceleration > 0 ? settings.acceleration : Double.POSITIVE_INFINITY;
        double brakingStrength = settings.deceleration > 0
                ? settings.deceleration / Math.max(1, constants.brakingDeceleration)
                : Double.NaN;
        for (int i = 0; i < chain.size(); i++) {
            Path path = chain.getPath(i);
            path.setMaxAcceleration(acceleration);
            if (!Double.isNaN(brakingStrength)) {
                path.setBrakingStrength(brakingStrength);
            }
        }
        return chain;
    }

    /** Top speed as a power limit: maxSpeed / Follower maxVelocity. */
    private double powerLimit() {
        if (!(settings.maxSpeed > 0)) {
            return 1;
        }
        return MathUtil.clamp(settings.maxSpeed / Math.max(1, follower.getConstants().maxVelocity), 0.1, 1);
    }

    // ---------------------------------------------------------------- information

    public State getState() {
        return state;
    }

    /** Going to, blocked on the way to, or locked on a spot: the sticks do not drive. */
    public boolean isActive() {
        return state != State.OFF;
    }

    public boolean isLocked() {
        return state == State.LOCKED;
    }

    /** The spot button running (0 to 3), or -1. */
    public int getActiveSlot() {
        return activeSlot;
    }

    /** The spot being driven to or held, or null when off. */
    public Pose getTarget() {
        return target;
    }

    /** True on the loop the robot locked (for a rumble). */
    public boolean justLocked() {
        return justLocked;
    }

    /** Inches between the robot and the spot (NaN when off). */
    public double distanceToSpot() {
        return target == null ? Double.NaN : follower.getPose().distanceTo(target);
    }

    /** Heading error to the spot in degrees (NaN when off). */
    public double headingErrorDegrees() {
        return target == null ? Double.NaN
                : Math.toDegrees(MathUtil.angleDifference(target.heading, follower.getPose().heading));
    }

    /** True when locked short of the spot because the way was blocked (retryAfter = 0). */
    public boolean isLockedShort() {
        return state == State.LOCKED && holding != null && target != null && holding.distanceTo(target) > 1;
    }

    /** How many times it set off for the current spot (retries after being blocked included). */
    public int getAttempts() {
        return attempts;
    }

    public Settings getSettings() {
        return settings;
    }

    /** One line for the Driver Station. */
    public String describe() {
        if (state == State.OFF) {
            return "off";
        }
        Slot slot = activeSlot >= 0 ? settings.slot(activeSlot) : null;
        String name = slot == null ? "spot" : slot.spot.name();
        String release = slot == null ? "" : " (" + slot.buttonName() + " again = release)";
        switch (state) {
            case GOING:
                return String.format(Locale.US, "GOING to %s, %.0f in%s", name, distanceToSpot(), release);
            case BLOCKED:
                return String.format(Locale.US, "BLOCKED on the way to %s, retrying%s", name, release);
            default:
                Pose held = holding == null ? target : holding;
                Pose pose = follower.getPose();
                return String.format(Locale.US, "LOCKED on %s%s, %.1f in %.1f deg off%s", name,
                        isLockedShort() ? " (short: blocked)" : "", pose.distanceTo(held),
                        Math.abs(Math.toDegrees(MathUtil.angleDifference(held.heading, pose.heading))), release);
        }
    }
}
