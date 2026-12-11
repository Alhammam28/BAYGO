package com.baymax.baygo.robot;

import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.baymax.KarateChip;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.season.biobuzz.TargetSelector;
import com.baymax.baygo.teleop.GamepadButton;

/** How BaygoRobot.drive(gamepad1, gamepad2) feels: buttons, spot buttons, shooting limits. */
public class DriverControls {
    /**
     * Spot buttons: drive to a spot by itself and lock there (press again to give the robot back).
     * Buttons, spots, top speed, speed-up and slow-down. Dashboard: "Controls/lock".
     */
    public final SpotLock.Settings lock = new SpotLock.Settings();

    /** The KARATE chip (defense driving and the stance). Dashboard: "Controls/karate". */
    public final KarateChip karate = new KarateChip();

    /** BAYMAX, the robot's healthcare companion: Ows, pain scale, low battery care. Dashboard: "Controls/baymax". */
    public final Baymax.Settings baymax = new Baymax.Settings();

    /** Wheel slip and traction control (drive encoders against odometry). Dashboard: "Controls/slip". */
    public final SlipDetector.Settings slip = new SlipDetector.Settings();

    /** Driver (gamepad1) buttons. A spot button on the same button wins over these. */
    @Tune(help = "gamepad1: the HIVE tipped (aim at the other CELL)")
    public GamepadButton hiveTippedButton = GamepadButton.X;
    @Tune(help = "gamepad1: keep the chassis facing the HIVE (on/off)")
    public GamepadButton aimButton = GamepadButton.Y;
    @Tune(help = "gamepad1: hold for slow mode")
    public GamepadButton slowButton = GamepadButton.RIGHT_BUMPER;
    @Tune(help = "gamepad1: field-centric / robot-centric")
    public GamepadButton fieldCentricButton = GamepadButton.BACK;
    @Tune(help = "gamepad1: field-centric forward = where the robot faces now")
    public GamepadButton resetHeadingButton = GamepadButton.START;
    @Tune(help = "gamepad1 D-pad snaps the heading (up = away from your drivers)")
    public boolean dpadSnaps = true;
    @Tune(help = "gamepad1: swap the chip: HEALTHCARE (green, normal driving) / KARATE (red: defense, stance)")
    public GamepadButton chipButton = GamepadButton.LEFT_STICK_BUTTON;

    /** Stick shaping: ignore small movements, then square the input for fine control. */
    public double deadband = 0.05;
    public double stickCurve = 2.0;
    /** Turn stick scale (1 = full speed turning). */
    public double turnSpeed = 0.85;
    /** Speed limit while the slow-mode button is held. */
    public double slowPower = 0.4;
    /** Keep the heading locked when the driver is not turning. */
    public boolean headingHold = true;
    /** Shooting spot for the A button: distance in front of the CELL and slide toward your wall. */
    public double shotDistance = 36;
    public double shotSideways = 9;
    /** "Ready to shoot" window. */
    public double minShotDistance = 20;
    public double maxShotDistance = 80;
    @Tune(degrees = true, help = "Ready only within this angle of the CELL opening", min = 0, max = 90, step = 1)
    public double maxShotAngle = Math.toRadians(35);
    /** Which CELL to aim at: by field half (default), by HIVE state, or fixed. */
    public TargetSelector.Mode targetMode = TargetSelector.Mode.FIELD_HALF;
    /** Inches past the centre line before the aim switches halves (stops flipping on the line). */
    @Tune(help = "Inches past the centre line before the aim switches halves", min = 0, max = 24, step = 0.5)
    public double halfHysteresis = 4;
    /** Use the HIVE state (X button) for READY / advice / the A button. */
    public boolean trackHiveState = true;
    /** INIT warns when the battery (robot standing still) is below this many volts. */
    @Tune(help = "INIT warns below this battery voltage (robot standing still)", min = 10, max = 14, step = 0.1)
    public double lowBattery = 12.5;
    /** Rumble the gamepad at these many seconds left in TeleOp. */
    public double firstWarning = 30;
    public double lastWarning = 10;

    public DriverControls slowPower(double power) {
        slowPower = power;
        return this;
    }

    public DriverControls turnSpeed(double scale) {
        turnSpeed = scale;
        return this;
    }

    public DriverControls headingHold(boolean enabled) {
        headingHold = enabled;
        return this;
    }

    public DriverControls shootingSpot(double distanceInches, double sidewaysInches) {
        shotDistance = distanceInches;
        shotSideways = sidewaysInches;
        return this;
    }

    public DriverControls targetMode(TargetSelector.Mode mode) {
        targetMode = mode;
        return this;
    }

    public DriverControls halfHysteresis(double inches) {
        halfHysteresis = inches;
        return this;
    }

    public DriverControls trackHiveState(boolean enabled) {
        trackHiveState = enabled;
        return this;
    }

    public DriverControls shotRange(double minInches, double maxInches) {
        minShotDistance = minInches;
        maxShotDistance = maxInches;
        return this;
    }

    /**
     * Spot button {@code number} (1 to 4): this button on gamepad 1 or 2 drives to {@code spot}
     * and locks there. Example: {@code .spotButton(1, 1, GamepadButton.A, SpotLock.Spot.SHOOTING)}.
     */
    public DriverControls spotButton(int number, int gamepad, GamepadButton button, SpotLock.Spot spot) {
        lock.slot(number - 1).enabled(true).button(gamepad, button).spot(spot);
        return this;
    }

    /** Spot button {@code number} (1 to 4) going to a fixed spot written for RED (inches, degrees). */
    public DriverControls fixedSpotButton(int number, int gamepad, GamepadButton button,
                                          double x, double y, double headingDegrees) {
        lock.slot(number - 1).enabled(true).button(gamepad, button).fixed(x, y, headingDegrees);
        return this;
    }

    /** Switches spot button {@code number} (1 to 4) off. */
    public DriverControls noSpotButton(int number) {
        lock.slot(number - 1).enabled(false);
        return this;
    }

    /**
     * How the robot drives to a spot: top speed (in/s, 0 = full), speed-up (in/s^2, 0 = no limit)
     * and slow-down into the spot (in/s^2, 0 = the Follower braking settings).
     */
    public DriverControls spotDriving(double maxSpeed, double acceleration, double deceleration) {
        lock.driving(maxSpeed, acceleration, deceleration);
        return this;
    }
}
