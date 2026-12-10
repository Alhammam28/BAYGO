package org.firstinspires.ftc.teamcode.baygo;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.mechanisms.Flywheel;
import com.baymax.baygo.mechanisms.StallGuard;
import com.baymax.baygo.mechanisms.Turret;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.shooting.ShotCounter;
import com.baymax.baygo.shooting.ShotReadiness;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

/**
 * R2 shooter from the CAD: flywheel (83 head, goBILDA 5000), turret (84, 1620 rpm), the rear Gecko
 * kicker (100, 1620 rpm motor) that lifts balls into the head, the ramp-top gate servo (99) that
 * holds them until a shot, and the intake (97/98). Parts missing from the robot configuration are
 * skipped, so every OpMode still runs while the robot is being built.
 *
 * <p>Also: knows when a shot can score (BaygoConfig.READY, with auto-fire), counts the balls that
 * went through from the flywheel speed dips, rumbles and lights the gamepads when ready, and
 * unjams the intake and kicker when their current says they are stuck.
 */
public class Shooter {
    @Tune(help = "Kicker power while shooting", min = -1, max = 1, step = 0.05)
    public static double kickerPower = 1.0;
    @Tune(help = "Kicker power between shots (a little backward holds balls away from the wheel)", min = -1, max = 1, step = 0.05)
    public static double kickerIdlePower = 0;
    @Tune(help = "Intake power", min = -1, max = 1, step = 0.05)
    public static double intakePower = 1.0;
    @Tune(help = "Gate servo position that lets the balls through (find it with BAYGO 0 - Hardware Check)", min = 0, max = 1, step = 0.01)
    public static double gateOpen = 0.55;
    @Tune(help = "Gate servo position that holds the balls", min = 0, max = 1, step = 0.01)
    public static double gateClosed = 0.25;
    @Tune(help = "Flywheel speed while the shot table is empty", min = 0, max = 6000, step = 50)
    public static double defaultRpm = 3000;
    @Tune(help = "During a volley keep feeding while the flywheel is within this of its target, rpm", min = 50, max = 2000, step = 25)
    public static double volleyRecoverRpm = 300;
    @Tune(help = "End an auto volley early once every loaded ball was counted")
    public static boolean endVolleyWhenEmpty = true;
    @Tune(help = "Seconds between motor current reads (each read costs a little loop time)", min = 0.02, max = 1, step = 0.02)
    public static double currentReadPeriod = 0.1;
    @Tune(help = "Rumble the gamepads when a shot becomes ready, ms (0 = off)", min = 0, max = 1000, step = 50)
    public static int readyRumbleMs = 150;

    private final Flywheel flywheel;
    private final Turret turret;
    private final VelocityMechanism kicker;
    private final Servo gate;
    private final VelocityMechanism intake;
    private final ShotReadiness readiness = BaygoConfig.READY;
    private final ShotCounter counter = BaygoConfig.SHOT_COUNTER;
    private final StallGuard intakeGuard = BaygoConfig.INTAKE_GUARD;
    private final StallGuard kickerGuard = BaygoConfig.KICKER_GUARD;

    private boolean feeding;
    private boolean spinning;
    private boolean aimOk;
    private boolean volley;
    private int volleyShots;
    private double lastShotTime = Double.NEGATIVE_INFINITY;
    private double intakeDirection;
    private double lastGatePosition = Double.NaN;
    private int loggedIntakeJams;
    private int loggedKickerJams;
    private int ledColor = -1;

    /** @param resetTurret true in autonomous INIT with the turret pointing forward, false in TeleOp */
    public Shooter(HardwareMap hardwareMap, boolean resetTurret) {
        flywheel = new Flywheel(hardwareMap, BaygoConfig.FLYWHEEL);
        turret = new Turret(hardwareMap, BaygoConfig.TURRET, resetTurret);
        // Kicker and intake: BaygoConfig.KICKER / INTAKE (motors, directions, POWER or VELOCITY
        // control), unjammed by the stall guards when their current says they are stuck.
        kicker = new VelocityMechanism(hardwareMap, BaygoConfig.KICKER).setJamGuard(kickerGuard);
        intake = new VelocityMechanism(hardwareMap, BaygoConfig.INTAKE).setJamGuard(intakeGuard);
        gate = hardwareMap.tryGet(Servo.class, BaygoConfig.Names.GATE);
        readiness.reset();
        counter.reset();
        intakeGuard.reset();
        kickerGuard.reset();
        feed(false);
    }

    private static double now() {
        return System.nanoTime() * 1e-9;
    }

    /** Points the turret at the HIVE and, if spinning, sets the flywheel for this distance. Call every loop. */
    public void track(BaygoRobot robot, boolean spinning) {
        turret.aim(robot.turretAngleToHive());
        turret.update();
        if (spinning) {
            double rpm = robot.flywheelSpeedForShot();
            flywheel.setTargetRpm(Double.isNaN(rpm) ? defaultRpm : rpm);
        } else {
            flywheel.stop();
        }
        afterAiming(robot, spinning);
    }

    /** Points the turret at the HIVE and runs the flywheel at a fixed speed (shot tuner). */
    public void trackAtRpm(BaygoRobot robot, double rpm) {
        turret.aim(robot.turretAngleToHive());
        turret.update();
        flywheel.setTargetRpm(rpm);
        afterAiming(robot, rpm > 0);
    }

    private void afterAiming(BaygoRobot robot, boolean spinningNow) {
        double now = now();
        spinning = spinningNow;
        aimOk = robot.isInShootingPosition();
        if (!spinning) {
            readiness.idle("flywheel off");
        } else {
            Pose velocity = robot.getFollower().getVelocity();
            double flywheelError = flywheel.isAvailable() ? flywheel.getTargetRpm() - flywheel.getRpm() : 0;
            double turretError = turret.isAvailable() ? turret.getTargetAngle() - turret.getAngle() : 0;
            readiness.update(now, flywheelError, turretError, Math.hypot(velocity.x, velocity.y),
                    aimOk, robot.isTargetCellUp());
        }
        if (flywheel.isAvailable() && counter.update(flywheel.getTargetRpm(), flywheel.getRpm(), feeding)) {
            lastShotTime = now;
            volleyShots++;
            robot.getHive().shotFired();
        }
        refreshFeed();
        showOnDashboard();
    }

    /** Flywheel at speed and turret on target (missing parts count as ready). */
    public boolean isReady() {
        boolean flywheelReady = !flywheel.isAvailable() || flywheel.isAtSpeed();
        boolean turretReady = !turret.isAvailable() || turret.isOnTarget();
        return flywheelReady && turretReady;
    }

    /** Everything for a scoring shot, with the reason when not (updated by track()). */
    public ShotReadiness.Status getReadiness() {
        return readiness.last();
    }

    /**
     * The shoot button (or auto-fire): starts feeding once everything is ready, then keeps
     * feeding while it is held, the shot can still score and the flywheel stays close to speed
     * (every ball slows it down for a moment). Call every loop after track().
     */
    public void shoot(boolean wanted) {
        if (!wanted || !spinning || !aimOk) {
            volley = false;
            feed(false);
            return;
        }
        if (readiness.last().ready) {
            volley = true;
        }
        double error = flywheel.isAvailable() ? Math.abs(flywheel.getTargetRpm() - flywheel.getRpm()) : 0;
        feed(volley && error <= volleyRecoverRpm);
    }

    /** true: open the gate and run the kicker into the flywheel. false: close the gate. */
    public void feed(boolean on) {
        if (on && !feeding) {
            volleyShots = 0;
        }
        feeding = on;
        refreshFeed();
    }

    /** An auto volley is done: every loaded ball was counted and the last one is gone. */
    public boolean isVolleyEmpty() {
        return endVolleyWhenEmpty && feeding && volleyShots > 0 && counter.isEmpty() && now() - lastShotTime > 0.2;
    }

    /** 1 = intake, -1 = spit out, 0 = off. */
    public void intake(double direction) {
        intakeDirection = direction;
        refreshFeed();
    }

    /**
     * Driver feedback: a rumble when a shot becomes ready, and the light of PS4/PS5 gamepads:
     * green ready, yellow getting ready, red cannot score from here, off while the flywheel is off.
     */
    public void feedback(Gamepad... gamepads) {
        ShotReadiness.Status status = readiness.last();
        int color = !spinning ? 0 : status.ready ? 1 : aimOk ? 2 : 3;
        for (Gamepad gamepad : gamepads) {
            if (gamepad == null) {
                continue;
            }
            if (status.becameReady && readyRumbleMs > 0) {
                gamepad.rumble(readyRumbleMs);
            }
            if (color != ledColor) {
                double[] rgb = color == 1 ? new double[] {0, 1, 0}
                        : color == 2 ? new double[] {1, 0.6, 0}
                        : color == 3 ? new double[] {1, 0, 0}
                        : new double[] {0, 0, 0.25};
                gamepad.setLedColor(rgb[0], rgb[1], rgb[2], Gamepad.LED_DURATION_CONTINUOUS);
            }
        }
        ledColor = color;
    }

    public void stop() {
        flywheel.stop();
        turret.stop();
        spinning = false;
        volley = false;
        feed(false);
        intake(0);
    }

    public Flywheel getFlywheel() {
        return flywheel;
    }

    public Turret getTurret() {
        return turret;
    }

    public VelocityMechanism getIntake() {
        return intake;
    }

    public VelocityMechanism getKicker() {
        return kicker;
    }

    public ShotCounter getShotCounter() {
        return counter;
    }

    public boolean isFeeding() {
        return feeding;
    }

    /**
     * Applies the feed and intake state (so values changed on the dashboard apply at once). The
     * kicker and intake mechanisms run their stall guards: a stuck roller runs backwards for a
     * moment, then forwards again. Motor currents are slow to read, so only every currentReadPeriod.
     */
    private void refreshFeed() {
        double gatePosition = feeding ? gateOpen : gateClosed;
        if (gate != null && gatePosition != lastGatePosition) {
            gate.setPosition(gatePosition);
            lastGatePosition = gatePosition;
        }
        kicker.setCurrentReadPeriod(currentReadPeriod);
        intake.setCurrentReadPeriod(currentReadPeriod);
        kicker.run(feeding ? kickerPower : kickerIdlePower);
        intake.run(intakeDirection * intakePower);
        kicker.update();
        intake.update();
        if (intake.getJams() != loggedIntakeJams) {
            loggedIntakeJams = intake.getJams();
            BaygoDashboard.log("intake stuck (" + Math.round(intake.getCurrent() * 10) / 10.0 + " A): unjamming");
        }
        if (kicker.getJams() != loggedKickerJams) {
            loggedKickerJams = kicker.getJams();
            BaygoDashboard.log("kicker stuck (" + Math.round(kicker.getCurrent() * 10) / 10.0 + " A): unjamming");
        }
    }

    private void showOnDashboard() {
        if (!BaygoDashboard.isRunning()) {
            return;
        }
        if (flywheel.isAvailable()) {
            BaygoDashboard.put("flywheel/rpm", flywheel.getRpm());
            BaygoDashboard.put("flywheel/target", flywheel.getTargetRpm());
            BaygoDashboard.put("flywheel/power", flywheel.getPower());
            BaygoDashboard.put("flywheel/atSpeed", flywheel.isAtSpeed());
            BaygoDashboard.put("flywheel/battery", flywheel.getVoltage());
        }
        if (turret.isAvailable()) {
            BaygoDashboard.put("turret/angle", Math.toDegrees(turret.getAngle()));
            BaygoDashboard.put("turret/target", Math.toDegrees(turret.getTargetAngle()));
            BaygoDashboard.put("turret/power", turret.getPower());
            BaygoDashboard.put("turret/onTarget", turret.isOnTarget());
        }
        ShotReadiness.Status status = readiness.last();
        BaygoDashboard.put("shooter/ready", status.ready);
        BaygoDashboard.put("shooter/why", status.reason);
        BaygoDashboard.put("shooter/autoFire", readiness.autoFire);
        BaygoDashboard.put("shooter/feeding", feeding);
        BaygoDashboard.put("shooter/shots", counter.getShots());
        BaygoDashboard.put("shooter/loaded", counter.getLoaded());
        BaygoDashboard.put("intake/direction", intakeDirection);
        intake.show("intake");
        kicker.show("kicker");
    }

    public String status() {
        String flywheelText = flywheel.isAvailable()
                ? String.format(Locale.US, "flywheel %.0f/%.0f rpm", flywheel.getRpm(), flywheel.getTargetRpm())
                : "flywheel MISSING";
        String turretText = turret.isAvailable()
                ? String.format(Locale.US, "turret %.1f -> %.1f deg", Math.toDegrees(turret.getAngle()), Math.toDegrees(turret.getTargetAngle()))
                : "turret MISSING";
        String reason = readiness.last().reason;
        return flywheelText + " | " + turretText
                + (kicker.isAvailable() ? "" : " | kicker MISSING")
                + (gate == null ? " | gate MISSING" : "")
                + (intake.isAvailable() ? "" : " | intake MISSING")
                + (intake.getWarning().isEmpty() ? "" : " | intake: " + intake.getWarning())
                + (kicker.getWarning().isEmpty() ? "" : " | kicker: " + kicker.getWarning())
                + (reason.isEmpty() ? "" : " | " + reason)
                + " | shots " + counter.getShots();
    }
}
