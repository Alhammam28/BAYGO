package com.baymax.baygo.sim;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.FieldShape;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.robot.DriverCommand;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.teleop.ButtonEdges;
import com.baymax.baygo.teleop.GamepadButton;
import com.baymax.baygo.util.Alliance;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Driver practice on a laptop: the real BAYGO TeleOp driving (BaygoRobot.drive, auto-aim,
 * auto-drive to the shooting spot and PARK) on a simulated robot, with a simple shooter, the
 * HIVE and a 2:00 TeleOp clock. One gamepad (standard browser layout) plays both drivers: the
 * driving and spot buttons follow DriverControls exactly like on the robot (by default A shooting
 * spot + lock, B PARK + lock, R3 lock here, L3 chip HEALTHCARE / KARATE, X HIVE tipped, Y aim
 * chassis, d-pad snaps, back field-centric, start resets heading, RB slow), plus the shooter: LB
 * flywheel on/off (tap), RT
 * shoot (when ready), LT intake (at a FLOWER or in your LOADING ZONE). Holding LB and pressing a
 * spot button teaches that spot right where the robot is. {@link #setDefense} adds a defense
 * robot that comes and pushes.
 */
public final class PracticeSession {
    public static final double TELEOP_SECONDS = 120;
    public static final int A = 0;
    public static final int B = 1;
    public static final int X = 2;
    public static final int Y = 3;
    public static final int LB = 4;
    public static final int RB = 5;
    public static final int LT = 6;
    public static final int RT = 7;
    public static final int BACK = 8;
    public static final int START = 9;
    public static final int LEFT_STICK = 10;
    public static final int RIGHT_STICK = 11;
    public static final int UP = 12;
    public static final int DOWN = 13;
    public static final int LEFT = 14;
    public static final int RIGHT = 15;

    /** Balls the simulated robot holds. */
    public int capacity = 4;
    /** Balls in the upward CELL that make the HIVE tip. */
    public int ballsPerTip = 3;

    private final SimulatedMecanum robot;
    private final BaygoRobot baygo;
    private final Alliance alliance;
    private final ShotReadiness readiness;
    private final double[] axes = new double[4];
    private final double[] buttons = new double[17];
    private final boolean[] previous = new boolean[17];
    private final ButtonEdges edges = new ButtonEdges();
    private final DriverControls controls;
    private DefenseBot defense;
    private PracticeChallenge challenge = new PracticeChallenge(PracticeChallenge.Kind.FREE);
    private boolean flywheelTap;
    private double worstPushedOff;

    private double time;
    private double rpm;
    private double turret;
    private boolean spinning;
    private int loaded = 3;
    private int shots;
    private int scored;
    private int tips;
    private int inCell;
    private double lastFeed = -1;
    private double loading;
    private String message = "Go!";

    public PracticeSession(Alliance alliance, FollowerConstants constants, ShotSolver shot, DriverControls controls,
                           double strafeMultiplier, ShotReadiness readiness) {
        this.alliance = alliance;
        this.controls = controls;
        this.readiness = readiness == null ? new ShotReadiness() : readiness;
        robot = new SimulatedMecanum();
        SimModel.DEFAULT.applyTo(robot, constants);
        robot.strafeMultiplier = strafeMultiplier;
        // The field walls and the HIVE frame stop the robot, like on the real field.
        robot.fieldSize = BioBuzz.FIELD_SIZE;
        robot.robotHalfSize = BioBuzz.ROBOT_HALF_SIZE;
        robot.addObstacle(BioBuzz.CENTER - BioBuzz.FRAME_HALF_X, BioBuzz.CENTER - BioBuzz.FRAME_HALF_Y,
                BioBuzz.CENTER + BioBuzz.FRAME_HALF_X, BioBuzz.CENTER + BioBuzz.FRAME_HALF_Y);
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        baygo = new BaygoRobot(follower, alliance, shot, controls);
        baygo.setStartingPose(StartPosition.CELL_SIDE.pose(alliance));
        baygo.setSaveTaughtSpots(false);
        baygo.startTeleOp();
        setDriverView(false);
        BaygoDashboard.clearDrawing("defense");
    }

    /**
     * true: a defense robot of the other alliance starts at its CELL_SIDE start, drives at your
     * robot, pushes it for a few seconds, backs off and comes again (practice holding a spot with
     * the spot lock). false: no defender.
     */
    public synchronized void setDefense(boolean on) {
        if (on && defense == null) {
            defense = new DefenseBot(robot, StartPosition.CELL_SIDE.pose(alliance.opposite()));
            defense.fieldSize = BioBuzz.FIELD_SIZE;
            defense.halfSize = BioBuzz.ROBOT_HALF_SIZE;
            defense.addObstacle(BioBuzz.CENTER - BioBuzz.FRAME_HALF_X, BioBuzz.CENTER - BioBuzz.FRAME_HALF_Y,
                    BioBuzz.CENTER + BioBuzz.FRAME_HALF_X, BioBuzz.CENTER + BioBuzz.FRAME_HALF_Y);
            worstPushedOff = 0;
            message = "defense robot on: hold your spot";
        } else if (!on && defense != null) {
            defense.release();
            defense = null;
            BaygoDashboard.clearDrawing("defense");
            message = "defense robot off";
        }
    }

    public synchronized DefenseBot getDefense() {
        return defense;
    }

    /** The furthest the defender pushed the robot off a locked spot (inches). */
    public synchronized double getWorstPushedOff() {
        return worstPushedOff;
    }

    /**
     * false (default): the sticks follow the screen, the field drawn as everywhere else (stick up =
     * up the screen). true: like at the driver station, stick forward = away from your alliance wall
     * (the page then turns the field so that wall is at the bottom).
     */
    public synchronized void setDriverView(boolean driverView) {
        baygo.setDriverForward(driverView ? BioBuzz.driverForward(alliance) : Math.PI / 2);
    }

    /** The gamepad now: sticks {LX, LY, RX, RY} and button values 0 to 1 (triggers included). */
    public synchronized void setInput(double[] newAxes, double[] newButtons) {
        System.arraycopy(newAxes, 0, axes, 0, Math.min(axes.length, newAxes.length));
        java.util.Arrays.fill(buttons, 0);
        System.arraycopy(newButtons, 0, buttons, 0, Math.min(buttons.length, newButtons.length));
    }

    /**
     * A driver challenge with fixed conditions: its own time limit, balls at the start and the
     * defense robot on or off. Call before the first step. FREE is the normal 2:00 TeleOp.
     */
    public synchronized void setChallenge(PracticeChallenge.Kind kind) {
        challenge = new PracticeChallenge(kind);
        loaded = challenge.getKind().startBalls;
        if (challenge.getKind() != PracticeChallenge.Kind.FREE) {
            setDefense(challenge.getKind().defense);
            message = challenge.getKind().label + ": go!";
        }
    }

    public synchronized PracticeChallenge getChallenge() {
        return challenge;
    }

    public synchronized boolean isFinished() {
        return challenge.isDone();
    }

    /** Seconds since the start. */
    public synchronized double getTime() {
        return time;
    }

    /** One step of the simulation, dt seconds. */
    public synchronized void step(double dt) {
        boolean running = !challenge.isDone();
        DriverCommand command = new DriverCommand();
        if (running) {
            // The one laptop pad is gamepad1 and gamepad2, so spot buttons on either work.
            edges.update(buttons, buttons);
            command.forward = -axes[1];
            command.left = -axes[0];
            command.turn = -axes[2];
            baygo.readButtons(edges, command);
            // LB: flywheel on/off when it is let go, unless it was held to teach a spot.
            if (pressed(LB)) {
                flywheelTap = true;
            }
            if (command.teachSpot >= 0) {
                if (controls.lock.teachButton == GamepadButton.LEFT_BUMPER) {
                    flywheelTap = false;
                }
                message = "spot " + (command.teachSpot + 1) + " taught here (Save on the Tuning tab keeps it)";
            }
            if (released(LB) && flywheelTap) {
                flywheelTap = false;
                spinning = !spinning;
                message = spinning ? "flywheel on" : "flywheel off";
            }
        }
        for (int i = 0; i < previous.length; i++) {
            previous[i] = held(i);
        }
        baygo.update();
        baygo.drive(command);

        // Shooter: flywheel lag, turret slew, readiness, feeding.
        double target = spinning ? baygo.flywheelSpeedForShot() : 0;
        if (Double.isNaN(target)) {
            target = 3000;
        }
        rpm += (target - rpm) * Math.min(1, dt / 0.35);
        double turretTarget = baygo.turretAngleToHive();
        double turretError = Math.atan2(Math.sin(turretTarget - turret), Math.cos(turretTarget - turret));
        turret += Math.max(-6 * dt, Math.min(6 * dt, turretError));
        Pose velocity = robot.getVelocity();
        double speed = Math.hypot(velocity.x, velocity.y);
        ShotReadiness.Status status = readiness.update(time, target - rpm, turretError, speed,
                baygo.isInShootingPosition(), baygo.isTargetCellUp());
        boolean wantShot = running && spinning && (buttons[RT] > 0.5 || readiness.autoFire);
        if (wantShot && status.ready && loaded > 0 && time - lastFeed > 0.25) {
            loaded--;
            shots++;
            lastFeed = time;
            rpm -= 400;
            scored++;
            inCell++;
            message = "scored " + scored;
            if (inCell >= ballsPerTip) {
                baygo.hiveTipped();
                tips++;
                inCell = 0;
                message = "TIP " + tips + "! " + baygo.getHive().getUpCell() + " CELL up";
            }
        } else if (wantShot && loaded == 0) {
            message = "empty: intake at a FLOWER";
        }
        if (running && buttons[LT] > 0.3 && canLoad(baygo.getPose())) {
            loading += dt;
            if (loading >= 0.5 && loaded < capacity) {
                loading = 0;
                loaded++;
                message = "loaded " + loaded;
            }
        } else {
            loading = 0;
        }

        if (defense != null) {
            if (running) {
                defense.step(dt);
            } else {
                defense.release();
            }
            if (baygo.isLockedOnSpot() && defense.isPushing()) {
                worstPushedOff = Math.max(worstPushedOff, baygo.getPose().distanceTo(baygo.getSpotLock().getTarget()));
            }
        }
        robot.step(dt);
        if (running) {
            time += dt;
            Pose velocityNow = robot.getVelocity();
            challenge.update(time, dt, scored, baygo.getPose(), Math.hypot(velocityNow.x, velocityNow.y),
                    baygo.parkSpot(), baygo.shootingSpot());
            if (challenge.isDone()) {
                message = challenge.summary();
            }
        }
        publish(status, target);
    }

    private boolean canLoad(Pose pose) {
        if (BioBuzz.robotInLoadingZone(pose, alliance)) {
            return true;
        }
        Vector2d[] flowers = {
                BioBuzz.RED_WALL_FLOWER, BioBuzz.RED_FAR_FLOWER,
                BioBuzz.RED_WALL_FLOWER.rotate180(BioBuzz.FIELD_SIZE), BioBuzz.RED_FAR_FLOWER.rotate180(BioBuzz.FIELD_SIZE)};
        for (Vector2d flower : flowers) {
            if (flower.distanceTo(pose.position()) < 22) {
                return true;
            }
        }
        return false;
    }

    private boolean held(int index) {
        return buttons[index] > 0.5;
    }

    private boolean pressed(int index) {
        return held(index) && !previous[index];
    }

    private boolean released(int index) {
        return !held(index) && previous[index];
    }

    private void publish(ShotReadiness.Status status, double target) {
        BaygoDashboard.put("practice/time", Math.max(0, challenge.getKind().seconds - time));
        BaygoDashboard.put("practice/challenge", challenge.getKind().name());
        BaygoDashboard.put("practice/progress", challenge.getProgress());
        BaygoDashboard.put("practice/loaded", loaded);
        BaygoDashboard.put("practice/scored", scored);
        BaygoDashboard.put("practice/tips", tips);
        BaygoDashboard.put("practice/message", message);
        BaygoDashboard.put("practice/spotButtons", baygo.spotButtonsHelp());
        BaygoDashboard.put("shooter/ready", status.ready);
        BaygoDashboard.put("shooter/why", status.reason);
        BaygoDashboard.put("flywheel/rpm", rpm);
        BaygoDashboard.put("flywheel/target", target);
        BaygoDashboard.put("turret/angle", Math.toDegrees(turret));
        BaygoDashboard.put("practice/defense", defense == null ? "OFF" : defense.getState().name());
        if (defense != null) {
            BaygoDashboard.put("practice/pushedOff", worstPushedOff);
            // The other alliance's colour; the label a lighter shade so it reads on the dark field.
            String color = alliance == Alliance.RED ? "#3b82f6" : "#ef4444";
            String labelColor = alliance == Alliance.RED ? "#93c5fd" : "#fca5a5";
            Pose pose = defense.getPose();
            // Label on the far side from our robot, so neither robot covers it.
            Vector2d away = pose.position().minus(baygo.getPose().position());
            away = away.norm() > 1e-6 ? away.times(1 / away.norm()) : new Vector2d(0, -1);
            Vector2d label = pose.position().plus(away.times(defense.halfSize + 6));
            BaygoDashboard.draw("defense",
                    FieldShape.robot(pose, 2 * defense.halfSize).fill(color).stroke("#18181A"),
                    FieldShape.text(label.x, label.y, defense.isPushing() ? "PUSHING" : "DEFENSE").fill(labelColor).size(3));
        }
    }

    /** Numbers for the page's heads-up display. */
    public synchronized Map<String, Object> hud() {
        Map<String, Object> hud = new LinkedHashMap<>();
        hud.put("time", Math.max(0, challenge.getKind().seconds - time));
        hud.put("challenge", challenge.getKind().name());
        hud.put("progress", challenge.getProgress());
        hud.put("loaded", loaded);
        hud.put("shots", shots);
        hud.put("scored", scored);
        hud.put("tips", tips);
        hud.put("spinning", spinning);
        hud.put("ready", readiness.last().ready);
        hud.put("why", readiness.last().reason);
        hud.put("message", message);
        hud.put("upCell", baygo.getHive().getUpCell().name());
        hud.put("lock", baygo.getSpotLock().getState().name());
        hud.put("spotButtons", baygo.spotButtonsHelp());
        hud.put("defense", defense == null ? "OFF" : defense.getState().name());
        hud.put("pushedOff", worstPushedOff);
        return hud;
    }

    public BaygoRobot getRobot() {
        return baygo;
    }
}
