package com.baymax.baygo.robot;

import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.baymax.CareChip;
import com.baymax.baygo.baymax.CareReport;
import com.baymax.baygo.baymax.FistBump;
import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.FieldShape;
import com.baymax.baygo.drive.Drivetrain;
import com.baymax.baygo.drive.MecanumDrivetrain;
import com.baymax.baygo.drive.WheelSpeeds;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.ObstacleRouter;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.Hive;
import com.baymax.baygo.season.biobuzz.HiveAiming;
import com.baymax.baygo.season.biobuzz.TargetSelector;
import com.baymax.baygo.shooting.ShotSolution;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.teleop.ButtonEdges;
import com.baymax.baygo.teleop.DriverInputs;
import com.baymax.baygo.teleop.GamepadButton;
import com.baymax.baygo.util.Alliance;
import com.baymax.baygo.util.MatchMemory;
import com.baymax.baygo.util.BaygoTelemetry;
import com.baymax.baygo.util.MatchTimer;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Everything in one object: call {@link #update()} every loop, then ask it what you need.
 * <pre>
 * robot.update();
 * double distance = robot.distanceToHive();      // inches from the shooter to the upward CELL
 * double turret = robot.turretAngleToHive();     // radians to turn the turret
 * robot.drive(gamepad1, gamepad2);               // all driving features, one call
 * robot.addTelemetry(telemetry);
 * </pre>
 * Aiming follows the field half: in the bottom half (audience side) it aims at the NEAR CELL, in
 * the top half at the FAR CELL, the CELL whose opening faces the robot.
 * Default buttons of {@link #drive(Gamepad, Gamepad)} (all changeable in DriverControls and on the
 * dashboard): sticks = drive, RB (hold) = slow, X = the HIVE tipped, Y = aim the robot at the
 * HIVE, D-pad = snap heading, START/OPTIONS = reset field-centric forward, BACK = field/robot-centric.
 * Spot buttons ({@link SpotLock}): A = drive to the shooting spot and lock there, B = PARK and lock,
 * R3 (press the right stick) = lock right here. Press the same button again to drive normally;
 * while the robot goes or holds a spot the sticks do nothing, every other button still works.
 * L3 (press the left stick) swaps the chip ({@link CareChip}): HEALTHCARE (green, normal driving)
 * or KARATE (red: a straight stick, full-speed turning and the stance, where letting go of the
 * sticks plants the robot like a rock until a stick moves it again).
 * BAYMAX ({@link #baymax()}) watches it all: Ows, the pain scale, low battery care.
 */
public class BaygoRobot {
    private static final String HIVE_MEMORY = "biobuzz.hive.upCell";

    private final Follower follower;
    private final Alliance alliance;
    private final Hive hive;
    private final ShotSolver shotSolver;
    private final DriverControls controls;
    private final MatchTimer teleOpTimer = MatchTimer.forTeleOp();
    private final HiveAiming aiming;
    private final SpotLock spotLock;
    private final ButtonEdges buttons = new ButtonEdges();
    private final Map<String, ButtonJob> otherJobs = new LinkedHashMap<>();
    private boolean lockDrawn;
    private int taughtSlot = -1;
    private boolean saveTaughtSpots = true;
    private double taughtTime;
    private boolean taughtSaved;
    /** Field heading that "stick forward" drives toward (field-centric) and that D-pad up faces. */
    private double driverForward;
    private boolean fieldCentric = true;
    private boolean aimChassis;
    private boolean snapActive;
    private boolean autoDriving;
    private boolean slow;
    private TargetSelector.Mode appliedTargetMode;
    private final Baymax baymax;
    /** Wheel slip: drive encoders against odometry, with traction control (Controls/slip). */
    private final SlipDetector slipDetector;
    private CareChip chip = CareChip.HEALTHCARE;
    /** KARATE stance: the spot lock holds the robot where the driver let go of the sticks. */
    private boolean stance;
    private double sticksStillSince = Double.NaN;
    private boolean fistBumpPending;
    private SpotLock.State lastLockState = SpotLock.State.OFF;
    private boolean shoveNoted;
    /** The stance starts only when turning slower than this (rad/s) and this close to the heading wanted (rad). */
    private static final double STANCE_TURN_RATE = 0.6;
    private static final double STANCE_HEADING = Math.toRadians(4);
    /** Still moving this long after the sticks were let go (being pushed?): plant it anyway (s). */
    private static final double STANCE_MAX_WAIT = 0.6;
    /** Shoved this far off a locked spot is an Ow (inches). */
    private static final double SHOVE_OW = 4;

    public BaygoRobot(Follower follower, Alliance alliance, ShotSolver shotSolver, DriverControls controls) {
        this.follower = follower;
        this.alliance = alliance;
        this.shotSolver = shotSolver;
        this.controls = controls;
        this.hive = new Hive(alliance);
        this.driverForward = BioBuzz.driverForward(alliance);
        this.aiming = new HiveAiming(hive, new TargetSelector(controls.targetMode, controls.halfHysteresis), shotSolver);
        this.spotLock = new SpotLock(follower, controls.lock).setRouter(new SpotLock.Router() {
            @Override
            public PathChain route(Pose from, Pose to) {
                return BioBuzz.routedPath(from, to);
            }
        }).setObstacles(new SpotLock.Obstacles() {
            @Override
            public ObstacleRouter router() {
                return BioBuzz.router();
            }
        });
        appliedTargetMode = controls.targetMode;
        applyControls();
        aiming.update(follower.getPose(), Pose.ZERO);
        baymax = new Baymax(follower.getClock(), controls.baymax);
        slipDetector = new SlipDetector(controls.slip);
        setUpBaymax();
    }

    /** BAYMAX watches the battery, odometry, loop, buttons and spot lock; OpModes add their mechanisms. */
    private void setUpBaymax() {
        baymax.setBattery(new Baymax.Battery() {
            @Override
            public double volts() {
                return batteryVolts();
            }
        });
        baymax.addPatient(new Baymax.Patient() {
            @Override
            public void examine(CareReport report) {
                examineRobot(report);
            }
        });
        baymax.watchCount("Odometry", new Baymax.Counter() {
            @Override
            public int count() {
                return follower.getRejectedJumpCount();
            }
        }, "jumped: reading ignored", "Check the odometry pods (tension, wheels) and their cable");
        baymax.watchCount("Odometry", new Baymax.Counter() {
            @Override
            public int count() {
                return follower.getBadPoseCount();
            }
        }, "bad reading ignored", "Check the Pinpoint cable and ESD");
        baymax.watchCondition("Odometry", new Baymax.Condition() {
            @Override
            public boolean active() {
                return follower.isPoseLost();
            }
        }, "lost: motors stopped", "Check the Pinpoint cable / ESD, then restart the OpMode");
        baymax.watchCount("Wheels", new Baymax.Counter() {
            @Override
            public int count() {
                return slipDetector.getEpisodes();
            }
        }, "slipping: the wheels spin faster than the robot moves",
                "Pushing a robot or a wall? Drive around it. Slipping in free driving: check that the odometry pods touch the mat");
    }

    /** What BAYMAX finds wrong with the robot itself (mechanisms are added by the OpMode). */
    private void examineRobot(CareReport report) {
        double volts = batteryVolts();
        Pose velocity = follower.getVelocity();
        boolean standingStill = Math.hypot(velocity.x, velocity.y) < 2;
        if (!Double.isNaN(volts) && standingStill) {
            if (volts < controls.lowBattery - 1) {
                report.add("Battery", 7, String.format(Locale.US, "%.2f V standing still: nearly empty", volts),
                        "Change the battery now");
            } else if (volts < controls.lowBattery) {
                report.add("Battery", 4, String.format(Locale.US, "%.2f V standing still (under %.1f V)", volts,
                        controls.lowBattery), "Put in a charged battery before the match");
            }
        }
        if (!follower.isStartingPoseSet()) {
            report.add("Odometry", 3, "start pose never set: the robot thinks it is at (0, 0)",
                    "Call setStartingPose(...) in init");
        }
        if (follower.getLocalizer() instanceof com.baymax.baygo.localization.PinpointLocalizer) {
            String status = String.valueOf(((com.baymax.baygo.localization.PinpointLocalizer) follower.getLocalizer()).getStatus());
            if (status.startsWith("FAULT")) {
                report.add("Odometry", 8, "Pinpoint " + status, "Check the pods and the I2C cable");
            }
        }
        if (follower.isPoseLost()) {
            report.add("Odometry", 9, "returns garbage: motors stopped", "Check the Pinpoint cable / ESD, then restart");
        } else if (follower.getBadPoseCount() > 0) {
            report.add("Odometry", 2, follower.getBadPoseCount() + " bad readings ignored",
                    "Check the Pinpoint cable if this keeps growing");
        }
        if (follower.getRejectedJumpCount() > 0) {
            report.add("Odometry", Math.min(5, 2 + follower.getRejectedJumpCount() / 5),
                    follower.getRejectedJumpCount() + " jumps ignored", "Check the pods if this keeps growing");
        }
        double loop = follower.getAverageLoopTime();
        if (loop > BaygoTelemetry.SLOW_LOOP) {
            report.add("Loop", loop > 2 * BaygoTelemetry.SLOW_LOOP ? 6 : 4,
                    String.format(Locale.US, "slow loop %.0f ms", loop * 1000),
                    "Fewer sensor reads per loop, bulk reads on, no sleep()");
        }
        if (follower.getDuplicateUpdateCount() > 0) {
            report.add("Loop", 4, "follower.update() called twice per loop (" + follower.getDuplicateUpdateCount() + " times)",
                    "Call it once per loop");
        }
        List<String> clashes = buttonClashes();
        if (!clashes.isEmpty()) {
            report.add("Buttons", 3, clashes.get(0) + (clashes.size() > 1 ? " (+" + (clashes.size() - 1) + " more)" : ""),
                    "Change one of them on the dashboard (Controls)");
        }
    }

    /** DriverControls are read every loop, so changes from the dashboard apply right away. */
    private void applyControls() {
        aiming.minDistance = controls.minShotDistance;
        aiming.maxDistance = controls.maxShotDistance;
        aiming.maxOffAxis = controls.maxShotAngle;
        aiming.trackHiveState = controls.trackHiveState;
        aiming.getSelector().setHysteresis(controls.halfHysteresis);
        if (controls.targetMode != appliedTargetMode) {
            appliedTargetMode = controls.targetMode;
            aiming.getSelector().setMode(controls.targetMode);
        }
    }

    // ---------------------------------------------------------------- start and finish

    public void setStartingPose(Pose pose) {
        follower.setStartingPose(pose);
        aiming.update(pose, Pose.ZERO);
    }

    /** TeleOp: continue from where autonomous ended (pose and HIVE state). False if nothing was saved. */
    public boolean continueFromAuto() {
        if (MatchMemory.pose == null || MatchMemory.alliance != alliance) {
            return false;
        }
        setStartingPose(MatchMemory.pose);
        Object cell = MatchMemory.get(HIVE_MEMORY);
        if (cell instanceof Hive.Cell) {
            hive.setUpCell((Hive.Cell) cell);
        }
        return true;
    }

    /** Autonomous: call at the very end so TeleOp can continue from here. */
    public void saveForTeleOp() {
        MatchMemory.pose = follower.getPose();
        MatchMemory.alliance = alliance;
        MatchMemory.put(HIVE_MEMORY, hive.getUpCell());
    }

    // ---------------------------------------------------------------- every loop

    /** Reads the sensors, runs the follower, picks the CELL for this half and recomputes the shot. Call once per loop. */
    public void update() {
        follower.update();
        watchWheels();
        applyControls();
        spotLock.update();
        aiming.update(follower.getPose(), follower.getVelocity());
        watchSpotLock();
        baymax.setChip(chip.name(), stance);
        baymax.update();
        showOnDashboard();
    }

    /** Wheel slip: compares the drive encoders with the odometry and eases the power while the wheels spin. */
    private void watchWheels() {
        Drivetrain drivetrain = follower.getDrivetrain();
        if (!(drivetrain instanceof WheelSpeeds)) {
            return;
        }
        WheelSpeeds wheels = (WheelSpeeds) drivetrain;
        double now = follower.getClock().seconds();
        if (spotLock.isActive() && spotLock.getState() != SpotLock.State.GOING) {
            // Holding a spot (or the stance): pushing back is the lock's job, at full power.
            slipDetector.pause("holding a spot", now);
        } else {
            double[] speeds = controls.slip.enabled ? wheels.getWheelSpeeds() : null;
            slipDetector.update(speeds, follower.getVelocity(), follower.getPose().heading, now);
        }
        wheels.setPowerScale(slipDetector.getPowerScale());
    }

    /** Ows from the spot lock: blocked on the way, or shoved off a locked spot. */
    private void watchSpotLock() {
        SpotLock.State state = spotLock.getState();
        if (state == SpotLock.State.BLOCKED && lastLockState != SpotLock.State.BLOCKED) {
            baymax.ow("Spot lock", "blocked on the way to " + spotName(spotLock.getActiveSlot())
                            + (controls.lock.newAngle ? ": looking for a new angle" : ""),
                    controls.baymax.personality ? Baymax.NEW_ANGLE : "Drive around it, or wait for the way to clear");
        }
        lastLockState = state;
        double off = spotLock.isLocked() ? spotLock.distanceToSpot() : 0;
        if (off > SHOVE_OW && !shoveNoted) {
            shoveNoted = true;
            baymax.ow("Spot lock", String.format(Locale.US, "shoved %.0f in off %s: pushing back", off,
                    stance ? "the stance" : spotName(spotLock.getActiveSlot())), "");
        } else if (off < SHOVE_OW / 2) {
            shoveNoted = false;
        }
    }

    /** Robot, path, HIVE state and the shot on the BAYGO Dashboard (does nothing when it is off). */
    private void showOnDashboard() {
        if (!BaygoDashboard.isRunning()) {
            return;
        }
        BaygoDashboard.showFollower(follower);
        BaygoDashboard.battery(batteryVolts());
        ShotSolution shot = aiming.getShot();
        boolean ready = aiming.isReady();
        BaygoDashboard.put("aim/cell", aiming.getTargetCell().name());
        BaygoDashboard.put("aim/cellUp", aiming.isTargetUp());
        BaygoDashboard.put("aim/ready", ready);
        BaygoDashboard.put("aim/advice", aiming.advice());
        BaygoDashboard.put("aim/distance", shot.distance);
        BaygoDashboard.put("aim/turret", shot.robotRelativeAngleDegrees());
        if (!Double.isNaN(shot.flywheelSpeed)) {
            BaygoDashboard.put("aim/flywheelRpm", shot.flywheelSpeed);
        }
        BaygoDashboard.put("hive/upCell", hive.getUpCell().name());
        BaygoDashboard.put("hive/tips", hive.getTipCount());
        BaygoDashboard.put("drive/fieldCentric", fieldCentric);
        BaygoDashboard.put("drive/autoDriving", autoDriving);
        BaygoDashboard.put("drive/chip", chip.name());
        BaygoDashboard.put("drive/stance", stance);
        if (follower.getDrivetrain() instanceof WheelSpeeds) {
            BaygoDashboard.put("drive/grip", slipDetector.getStatus());
            BaygoDashboard.put("drive/slip", slipDetector.getSlip());
            BaygoDashboard.put("drive/powerScale", slipDetector.getPowerScale());
        }
        showSpotLock();

        Vector2d pivot = BioBuzz.hivePivot(alliance);
        double cellY = hive.target(hive.getUpCell()).y;
        String allianceColor = alliance.isRed() ? "#ef4444" : "#3b82f6";
        String aimColor = ready ? "#22c55e" : "#f59e0b";
        BaygoDashboard.draw("aim",
                FieldShape.rect(pivot.x - 11, cellY - 4, 22, 8).fill(allianceColor).alpha(0.3),
                FieldShape.rect(pivot.x - 11, cellY - 4, 22, 8).stroke(allianceColor).width(0.6),
                FieldShape.text(pivot.x, cellY, "UP").fill("#f8fafc").size(2.4),
                FieldShape.line(shot.shooterPosition, shot.aimPoint).stroke(aimColor).width(0.45).dashed(),
                FieldShape.circle(shot.target.x, shot.target.y, 1.6).fill(aimColor));
    }

    /** The spot being driven to or held, as a dashed robot: yellow going, green locked, red blocked. */
    private void showSpotLock() {
        BaygoDashboard.put("lock/state", spotLock.getState().name());
        if (!spotLock.isActive()) {
            BaygoDashboard.put("lock/spot", "-");
            if (lockDrawn) {
                BaygoDashboard.clearDrawing("lock");
                lockDrawn = false;
            }
            return;
        }
        Pose spot = spotLock.getTarget();
        String name = stance ? "STANCE" : spotName(spotLock.getActiveSlot());
        String color = stance ? CareChip.KARATE.color : spotLock.isLocked() ? "#4ade80"
                : spotLock.getState() == SpotLock.State.BLOCKED ? "#f87171" : "#F2C230";
        BaygoDashboard.put("lock/spot", name);
        BaygoDashboard.put("lock/distance", spotLock.distanceToSpot());
        BaygoDashboard.put("lock/headingError", spotLock.headingErrorDegrees());
        // A little bigger than the robot, so it still shows around the robot once it is there.
        double outline = BaygoDashboard.robotSize + 3;
        double labelY = spot.y > 20 ? spot.y - outline / 2 - 3 : spot.y + outline / 2 + 3;
        BaygoDashboard.draw("lock",
                FieldShape.robot(spot, outline).stroke(color).width(0.7).dashed(),
                FieldShape.text(spot.x, labelY, stance ? name : (spotLock.isLocked() ? "LOCKED " : "")
                        + name + (spotLock.isGoingAround() ? " (new angle)" : "")).fill(color).size(3));
        lockDrawn = true;
    }

    // ---------------------------------------------------------------- where am I, where is the HIVE

    public Pose getPose() {
        return follower.getPose();
    }

    public double getX() {
        return follower.getPose().x;
    }

    public double getY() {
        return follower.getPose().y;
    }

    public double getHeadingDegrees() {
        return Math.toDegrees(follower.getPose().heading);
    }

    /** Horizontal distance from the shooter to the CELL being aimed at (inches). */
    public double distanceToHive() {
        return aiming.getShot().distance;
    }

    /** Field direction from the shooter to the CELL being aimed at (degrees). */
    public double angleToHiveDegrees() {
        return aiming.getShot().fieldAngleDegrees();
    }

    /** Turret angle that points at the CELL being aimed at (radians, robot-relative, moving-shot corrected). */
    public double turretAngleToHive() {
        return aiming.getShot().robotRelativeAngle;
    }

    public double turretAngleToHiveDegrees() {
        return aiming.getShot().robotRelativeAngleDegrees();
    }

    /** Flywheel speed for the current distance from the shot table (NaN until it is calibrated). */
    public double flywheelSpeedForShot() {
        return aiming.getShot().flywheelSpeed;
    }

    /** The full shot: distance, angles, aim point, height difference, speed. */
    public ShotSolution getShot() {
        return aiming.getShot();
    }

    /** CELL being aimed at: NEAR in the bottom half, FAR in the top half (default mode). */
    public Hive.Cell getTargetCell() {
        return aiming.getTargetCell();
    }

    /** True when the CELL being aimed at is the upward one (from the HIVE state). */
    public boolean isTargetCellUp() {
        return aiming.isTargetUp();
    }

    /** A shot from here can score: right CELL is up, robot in front of it, distance OK. */
    public boolean isInShootingPosition() {
        return aiming.isReady();
    }

    /** What the drivers should do to be able to score. */
    public String shootingAdvice() {
        return aiming.advice();
    }

    /** Change how the CELL is chosen (field half, HIVE state, or fixed). */
    public void setTargetMode(TargetSelector.Mode mode) {
        aiming.getSelector().setMode(mode);
    }

    public HiveAiming getAiming() {
        return aiming;
    }

    public boolean isInLoadingZone() {
        return BioBuzz.robotInLoadingZone(follower.getPose(), alliance);
    }

    // ---------------------------------------------------------------- HIVE state

    /** The HIVE tipped: aim at the other CELL from now on. */
    public void hiveTipped() {
        hive.tipped();
    }

    public Hive getHive() {
        return hive;
    }

    // ---------------------------------------------------------------- TeleOp driving

    /** Call in start(): field-centric forward points away from your drivers, heading hold on. */
    public void startTeleOp() {
        teleOpTimer.start();
        follower.startTeleOpDrive();
        follower.setFieldCentricOffset(driverForward);
        follower.setHeadingHold(controls.headingHold);
    }

    /** All driving from the driver's gamepad only (spot buttons on gamepad 2 are ignored). */
    public void drive(Gamepad gamepad) {
        drive(gamepad, null);
    }

    /**
     * All driving features. The driver (gamepad1) drives; a spot button may sit on either gamepad.
     * Call every loop after update(). The SDK's own xWasPressed() and friends keep working.
     */
    public void drive(Gamepad driver, Gamepad operator) {
        buttons.update(driver, operator);
        DriverCommand command = new DriverCommand();
        command.forward = -driver.left_stick_y;
        command.left = -driver.left_stick_x;
        command.turn = -driver.right_stick_x;
        readButtons(buttons, command);
        drive(command);
        if (command.rumbleBlips > 0) {
            driver.rumbleBlips(command.rumbleBlips);
        }
        if (command.lockRumble == 2 && operator != null) {
            operator.rumble(LOCK_RUMBLE_MS);
        } else if (command.lockRumble > 0) {
            driver.rumble(LOCK_RUMBLE_MS);
        }
        if (command.chipRumble == 1) {
            driver.rumble(0.35, 0.35, 450);
        } else if (command.chipRumble == 2) {
            driver.runRumbleEffect(new Gamepad.RumbleEffect.Builder()
                    .addStep(1, 1, 90).addStep(0, 0, 70).addStep(1, 1, 90).build());
        }
        if (command.fistBump) {
            FistBump.play(driver, operator);
        }
        if (command.owRumble) {
            driver.rumble(0.6, 0.6, 120);
        }
    }

    private static final int LOCK_RUMBLE_MS = 250;

    /**
     * Fills in the buttons of a command from the bindings in DriverControls: the driving buttons on
     * gamepad1, each spot button on its own gamepad. A spot button wins over a driving button on the
     * same button. The laptop practice uses this too, so it feels like the robot.
     */
    public DriverCommand readButtons(ButtonEdges edges, DriverCommand command) {
        command.toggleFieldCentric = driverPressed(edges, controls.fieldCentricButton);
        command.resetHeading = driverPressed(edges, controls.resetHeadingButton);
        command.hiveTipped = driverPressed(edges, controls.hiveTippedButton);
        command.toggleAim = driverPressed(edges, controls.aimButton);
        if (controls.dpadSnaps) {
            command.snapUp = driverPressed(edges, GamepadButton.DPAD_UP);
            command.snapLeft = driverPressed(edges, GamepadButton.DPAD_LEFT);
            command.snapDown = driverPressed(edges, GamepadButton.DPAD_DOWN);
            command.snapRight = driverPressed(edges, GamepadButton.DPAD_RIGHT);
        }
        command.slow = edges.isDown(1, controls.slowButton) && spotButtonOn(1, controls.slowButton) < 0;
        command.toggleChip = driverPressed(edges, controls.chipButton);
        command.spot = -1;
        command.teachSpot = -1;
        GamepadButton teach = controls.lock.teachButton;
        for (int i = 0; i < SpotLock.Settings.SLOTS; i++) {
            SpotLock.Slot slot = controls.lock.slot(i);
            if (slot.isUsable() && edges.wasPressed(slot.gamepad, slot.button)) {
                if (teach != null && teach != GamepadButton.NONE && teach != slot.button && edges.isDown(slot.gamepad, teach)) {
                    command.teachSpot = i;
                } else {
                    command.spot = i;
                }
                break;
            }
        }
        return command;
    }

    private boolean driverPressed(ButtonEdges edges, GamepadButton button) {
        return edges.wasPressed(1, button) && spotButtonOn(1, button) < 0;
    }

    /** The spot button (0 to 3) using this gamepad button, or -1. */
    public int spotButtonOn(int gamepad, GamepadButton button) {
        for (int i = 0; i < SpotLock.Settings.SLOTS; i++) {
            SpotLock.Slot slot = controls.lock.slot(i);
            if (slot.isUsable() && slot.gamepad == gamepad && slot.button == button) {
                return i;
            }
        }
        return -1;
    }

    /**
     * The same driving from any input (the laptop practice simulator uses this): sticks, the
     * buttons of {@link #readButtons}, spot buttons, time-warning rumbles.
     */
    public void drive(DriverCommand command) {
        if (command.toggleChip) {
            setChip(chip.other());
            command.chipRumble = chip == CareChip.KARATE ? 2 : 1;
        }
        boolean karate = chip == CareChip.KARATE;
        double curve = karate ? controls.karate.stickCurve : controls.stickCurve;
        double turnScale = karate ? controls.karate.turnSpeed : controls.turnSpeed;
        double forward = DriverInputs.shape(command.forward, controls.deadband, curve);
        double left = DriverInputs.shape(command.left, controls.deadband, curve);
        double turn = DriverInputs.shape(command.turn, controls.deadband, curve) * turnScale;
        boolean sticksMoved = forward != 0 || left != 0 || turn != 0;
        if (fistBumpPending) {
            fistBumpPending = false;
            command.fistBump = true;
        }
        command.owRumble = baymax.justSaidOw() && controls.baymax.owRumble;

        // Buttons that do not move the base work all the time, even while a spot is held.
        if (command.toggleFieldCentric) {
            fieldCentric = !fieldCentric;
        }
        if (command.resetHeading) {
            follower.resetFieldCentricHeading();
        }
        if (command.hiveTipped) {
            hive.tipped();
        }
        if (command.toggleAim) {
            aimChassis = !aimChassis;
            snapActive = false;
        }
        if (command.teachSpot >= 0) {
            teachSpot(command.teachSpot);
            command.lockRumble = controls.lock.slot(command.teachSpot).gamepad;
        } else if (command.spot >= 0) {
            pressSpot(command.spot);
        }
        slow = command.slow;

        if (teleOpTimer.justReached(controls.firstWarning)) {
            command.rumbleBlips = 2;
        }
        if (teleOpTimer.justReached(controls.lastWarning)) {
            command.rumbleBlips = 4;
        }
        if (spotLock.justLocked() && controls.lock.rumble && !stance) {
            int slot = spotLock.getActiveSlot();
            if (slot >= 0 && controls.lock.slot(slot).spot == SpotLock.Spot.PARK) {
                // Parked and locked: a fist bump for both drivers.
                command.fistBump = true;
                baymax.fistBump();
            } else {
                command.lockRumble = slot >= 0 ? controls.lock.slot(slot).gamepad : 1;
            }
        }

        if (stance) {
            boolean snapPressed = command.snapUp || command.snapLeft || command.snapDown || command.snapRight;
            if (!spotLock.isActive() || spotLock.getActiveSlot() >= 0) {
                stance = false;   // a spot button (or something else) took over
            } else if (sticksMoved || !karate || snapPressed || command.toggleAim) {
                spotLock.release();
                stance = false;
                sticksStillSince = Double.NaN;
            }
        }

        if (spotLock.isActive()) {
            if (!controls.lock.sticksCancel || !sticksMoved) {
                return;   // the robot drives itself to the spot or holds it: sticks and snaps do nothing
            }
            spotLock.release();
        }

        if (command.snapUp) {
            snapHeading(driverForward);
        }
        if (command.snapLeft) {
            snapHeading(driverForward + Math.PI / 2);
        }
        if (command.snapDown) {
            snapHeading(driverForward + Math.PI);
        }
        if (command.snapRight) {
            snapHeading(driverForward - Math.PI / 2);
        }

        if (autoDriving) {
            if (!sticksMoved && follower.isBusy()) {
                return;
            }
            autoDriving = false;
            follower.startTeleOpDrive();
        }
        if (turn != 0) {
            snapActive = false;
        }
        if (aimChassis) {
            follower.faceTowards(hive.target(aiming.getTargetCell()).position());
        } else if (!snapActive) {
            follower.clearHeadingTarget();
        }
        // Low battery care: a little less top power while the battery sags (BAYMAX).
        follower.setTeleOpMaxPower((slow ? controls.slowPower : 1.0) * baymax.getPowerScale());
        follower.setTeleOpDrive(forward, left, turn, !fieldCentric);
        takeStance(karate, sticksMoved);
    }

    /** KARATE: sticks let go for a moment and the robot nearly stopped: plant it right here. */
    private void takeStance(boolean karate, boolean sticksMoved) {
        if (!karate || !controls.karate.stance || sticksMoved || autoDriving) {
            sticksStillSince = Double.NaN;
            return;
        }
        double now = follower.getClock().seconds();
        if (Double.isNaN(sticksStillSince)) {
            sticksStillSince = now;
        }
        Pose velocity = follower.getVelocity();
        boolean slowEnough = Math.hypot(velocity.x, velocity.y) < controls.karate.stanceSpeed
                && Math.abs(velocity.heading) < STANCE_TURN_RATE;
        boolean headingSettled = Math.abs(follower.getHeadingError()) < STANCE_HEADING;
        double idle = now - sticksStillSince;
        // Coasting to a stop first keeps the lock from pulling back; a robot that is being pushed is planted anyway.
        if (idle < controls.karate.stanceDelay
                || (!(slowEnough && headingSettled) && idle < controls.karate.stanceDelay + STANCE_MAX_WAIT)) {
            return;
        }
        Pose here = follower.getPose();
        double heading = aimChassis
                ? hive.target(aiming.getTargetCell()).position().minus(here.position()).angle()
                : here.heading;
        spotLock.goTo(-1, new Pose(here.x, here.y, heading));
        stance = true;
        sticksStillSince = Double.NaN;
    }

    // ---------------------------------------------------------------- spot buttons (go there and lock)

    /**
     * Same as pressing spot button {@code index} (0 to 3): drive to its spot and lock there, or give
     * the robot back when that spot is the one running.
     */
    public void pressSpot(int index) {
        SpotLock.Slot slot = controls.lock.slot(index);
        autoDriving = false;
        snapActive = false;
        stance = false;
        spotLock.press(index, spotPose(slot));
    }

    /**
     * Spot button {@code index} (0 to 3) becomes a FIXED spot right where the robot is now. It is
     * written for RED (turned for BLUE) and saved on the robot when the dashboard has storage.
     * Drivers do it by holding the teach button (default LB) and pressing the spot button.
     */
    public void teachSpot(int index) {
        SpotLock.Slot slot = controls.lock.slot(index);
        Pose here = follower.getPose();
        Pose stored = slot.mirrorForBlue ? BioBuzz.forAlliance(here, alliance) : here;
        slot.enabled = true;
        slot.fixed(Math.round(stored.x * 10) / 10.0, Math.round(stored.y * 10) / 10.0,
                Math.round(Math.toDegrees(stored.heading) * 2) / 2.0);
        taughtSlot = index;
        taughtTime = follower.getClock().seconds();
        taughtSaved = false;
        BaygoDashboard.tuning().touch();
        if (saveTaughtSpots && BaygoDashboard.tuning().getStorage() != null) {
            try {
                BaygoDashboard.tuning().saveGroup("Controls/lock/slot" + (index + 1) + "/");
                taughtSaved = true;
            } catch (java.io.IOException e) {
                BaygoDashboard.log("could not save the taught spot: " + e.getMessage());
            }
        }
        BaygoDashboard.log("spot " + (index + 1) + " (" + slot.buttonName() + ") taught at " + here);
    }

    /**
     * true (default): a taught spot is saved on the robot right away. false: it only changes the
     * value (the laptop practice, where Save on the Tuning tab keeps it).
     */
    public void setSaveTaughtSpots(boolean save) {
        saveTaughtSpots = save;
    }

    /** Where a spot button goes, for this alliance. */
    public Pose spotPose(SpotLock.Slot slot) {
        switch (slot.spot) {
            case SHOOTING:
                return shootingSpot();
            case PARK:
                return parkSpot();
            case WALL_FLOWER:
                return BioBuzz.forAlliance(BioBuzz.SPOTS.wallFlowerPickup(), alliance);
            case FAR_FLOWER:
                return BioBuzz.forAlliance(BioBuzz.SPOTS.farFlowerPickup(), alliance);
            case HERE:
                return follower.getPose();
            default:
                Pose fixed = new Pose(slot.x, slot.y, slot.heading);
                return slot.mirrorForBlue ? BioBuzz.forAlliance(fixed, alliance) : fixed;
        }
    }

    /** The shooting spot now: in front of the CELL worth scoring in (DriverControls.shotDistance, shotSideways). */
    public Pose shootingSpot() {
        return hive.shootingPose(aiming.scoringCell(), controls.shotDistance, controls.shotSideways);
    }

    /** The PARK spot of this alliance (partly inside the LOADING ZONE, BioBuzz.SPOTS). */
    public Pose parkSpot() {
        return BioBuzz.forAlliance(BioBuzz.SPOTS.park(), alliance);
    }

    /**
     * Field heading that pushing the stick forward drives toward (field-centric) and that D-pad up
     * faces. Default: away from your drivers. The laptop practice uses up-the-screen (90 degrees).
     */
    public void setDriverForward(double fieldHeading) {
        driverForward = MathUtil.normalizeAngle(fieldHeading);
        follower.setFieldCentricOffset(driverForward);
    }

    public double getDriverForward() {
        return driverForward;
    }

    /** Drives to any pose by itself and locks there (the button-free version). */
    public void goToAndLock(Pose target) {
        autoDriving = false;
        stance = false;
        spotLock.goTo(-1, target);
    }

    /** Locks the robot where it is; it pushes back when shoved. {@link #releaseSpot()} ends it. */
    public void lockHere() {
        goToAndLock(follower.getPose());
    }

    /** Gives the robot back to the sticks after a spot button or lockHere(). */
    public void releaseSpot() {
        spotLock.release();
    }

    /** True on the spot and holding it. */
    public boolean isLockedOnSpot() {
        return spotLock.isLocked();
    }

    public SpotLock getSpotLock() {
        return spotLock;
    }

    /** The buttons as seen this loop (after drive(gamepad1, gamepad2)): use it for your own buttons too. */
    public ButtonEdges getButtons() {
        return buttons;
    }

    /**
     * Tells BaygoRobot about another job on a button (for example the operator's flywheel button)
     * so a clash with a driving or spot button shows on the Driver Station. Calling it again with the
     * same job name replaces the button.
     */
    public void useButton(String job, int gamepad, GamepadButton button) {
        ButtonJob known = otherJobs.get(job);
        if (known == null || known.gamepad != gamepad || known.button != button) {
            otherJobs.put(job, new ButtonJob(job, gamepad, button));
        }
    }

    /** Buttons with two jobs, for example "gamepad1 X: HIVE tipped + spot 3 (FIXED)". Empty when fine. */
    public List<String> buttonClashes() {
        Map<String, String> uses = new LinkedHashMap<>();
        List<String> clashes = new ArrayList<>();
        claim(uses, clashes, 1, controls.hiveTippedButton, "HIVE tipped");
        claim(uses, clashes, 1, controls.aimButton, "aim chassis");
        claim(uses, clashes, 1, controls.slowButton, "slow");
        claim(uses, clashes, 1, controls.fieldCentricButton, "field-centric");
        claim(uses, clashes, 1, controls.resetHeadingButton, "reset heading");
        claim(uses, clashes, 1, controls.chipButton, "chip (healthcare / karate)");
        if (controls.dpadSnaps) {
            claim(uses, clashes, 1, GamepadButton.DPAD_UP, "snap heading");
            claim(uses, clashes, 1, GamepadButton.DPAD_DOWN, "snap heading");
            claim(uses, clashes, 1, GamepadButton.DPAD_LEFT, "snap heading");
            claim(uses, clashes, 1, GamepadButton.DPAD_RIGHT, "snap heading");
        }
        for (ButtonJob job : otherJobs.values()) {
            claim(uses, clashes, job.gamepad, job.button, job.name);
        }
        boolean[] teachClaimed = new boolean[3];
        for (int i = 0; i < SpotLock.Settings.SLOTS; i++) {
            SpotLock.Slot slot = controls.lock.slot(i);
            if (slot.isUsable()) {
                claim(uses, clashes, slot.gamepad, slot.button, "spot " + (i + 1) + " (" + slot.spot + ")");
                if (!teachClaimed[slot.gamepad]) {
                    teachClaimed[slot.gamepad] = true;
                    claim(uses, clashes, slot.gamepad, controls.lock.teachButton, "teach spots (hold)");
                }
            }
        }
        return clashes;
    }

    private static void claim(Map<String, String> uses, List<String> clashes, int gamepad, GamepadButton button,
                              String job) {
        if (button == null || button == GamepadButton.NONE) {
            return;
        }
        String key = "gamepad" + gamepad + " " + button.label();
        String earlier = uses.get(key);
        if (earlier == null) {
            uses.put(key, job);
        } else {
            clashes.add(key + ": " + earlier + " + " + job);
        }
    }

    /** "A SHOOTING | B PARK | R3 HERE": the spot buttons in use. */
    public String spotButtonsHelp() {
        StringBuilder help = new StringBuilder();
        for (int i = 0; i < SpotLock.Settings.SLOTS; i++) {
            SpotLock.Slot slot = controls.lock.slot(i);
            if (slot.isUsable()) {
                if (help.length() > 0) {
                    help.append(" | ");
                }
                help.append(slot.buttonName()).append(' ').append(slot.spot.name());
            }
        }
        return help.length() == 0 ? "none" : help.toString();
    }

    private String spotName(int slot) {
        return slot >= 0 ? controls.lock.slot(slot).spot.name() : "spot";
    }

    private static final class ButtonJob {
        final String name;
        final int gamepad;
        final GamepadButton button;

        ButtonJob(String name, int gamepad, GamepadButton button) {
            this.name = name;
            this.gamepad = gamepad;
            this.button = button;
        }
    }

    // ---------------------------------------------------------------- auto-drive (sticks cancel)

    /** Drives by itself to the shooting spot of the CELL worth scoring in, across the field if needed (sticks cancel). */
    public void goToShootingPosition() {
        goTo(hive.shootingPose(aiming.scoringCell(), controls.shotDistance, controls.shotSideways));
    }

    /** Drives by itself into your LOADING ZONE to PARK (sticks cancel). */
    public void goToLoadingZone() {
        goTo(BioBuzz.forAlliance(BioBuzz.SPOTS.park(), alliance));
    }

    /** Drives by itself to any pose, around the HIVE frame if needed (sticks cancel, no lock). */
    public void goTo(Pose target) {
        spotLock.clear();
        stance = false;
        PathChain path = BioBuzz.routedPath(follower.getPose(), target);
        follower.followPath(path);
        autoDriving = true;
    }

    /** Stops any automatic driving (auto-drive or a spot) and gives the robot back to the sticks. */
    public void cancelAutoDrive() {
        if (spotLock.isActive()) {
            spotLock.release();
        }
        if (autoDriving) {
            autoDriving = false;
            follower.startTeleOpDrive();
        }
    }

    public boolean isAutoDriving() {
        return autoDriving;
    }

    private void snapHeading(double heading) {
        snapActive = true;
        aimChassis = false;
        follower.setTeleOpHeadingTarget(MathUtil.normalizeAngle(heading));
    }

    // ---------------------------------------------------------------- BAYMAX and the chips

    /**
     * BAYMAX, the robot's healthcare companion: Ows, the pain scale and low battery care. Add your
     * mechanisms with {@code baymax().watch("Intake", intake)}; it is updated by {@link #update()}.
     */
    public Baymax baymax() {
        return baymax;
    }

    /** Wheel slip and traction control (drive encoders against odometry). */
    public SlipDetector getSlipDetector() {
        return slipDetector;
    }

    /** The chip in BAYMAX's slot: HEALTHCARE (normal driving) or KARATE (defense, stance). */
    public CareChip getChip() {
        return chip;
    }

    /** Puts a chip in (the chip button swaps them). */
    public void setChip(CareChip newChip) {
        if (newChip == null || newChip == chip) {
            return;
        }
        chip = newChip;
        if (chip != CareChip.KARATE && stance) {
            spotLock.release();
            stance = false;
        }
        BaygoDashboard.log(chip == CareChip.KARATE ? "KARATE chip in: defense driving, stance on"
                : "HEALTHCARE chip in: normal driving");
    }

    /** True while the KARATE stance plants the robot (the sticks move it again). */
    public boolean isInStance() {
        return stance;
    }

    /** Fist bump both drivers on the next drive(gamepad1, gamepad2) call, and on the dashboard. */
    public void fistBump() {
        fistBumpPending = true;
        baymax.fistBump();
    }

    // ---------------------------------------------------------------- information

    public Follower getFollower() {
        return follower;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public ShotSolver getShotSolver() {
        return shotSolver;
    }

    public MatchTimer getTeleOpTimer() {
        return teleOpTimer;
    }

    /** Battery voltage read by the drivetrain (NaN when unknown, for example in a simulation). */
    public double batteryVolts() {
        Drivetrain drivetrain = follower.getDrivetrain();
        return drivetrain instanceof MecanumDrivetrain ? ((MecanumDrivetrain) drivetrain).getVoltage() : Double.NaN;
    }

    /**
     * INIT checklist for the Driver Station: battery, odometry faults, start pose, slow loop and
     * button clashes. Things that otherwise only show up when the match has already started.
     */
    public void addPreMatchChecks(Telemetry telemetry) {
        addBattery(telemetry);
        List<String> problems = preMatchProblems();
        if (problems.isEmpty()) {
            telemetry.addLine("Pre-match checks: OK");
        }
        for (String problem : problems) {
            telemetry.addLine(problem);
        }
    }

    /**
     * "Battery 12.84 V" (with LOW under DriverControls.lowBattery), and with the dashboard on, which
     * numbered battery is in (the battery book: gamepad1 Y picks the next one in BAYGO's OpModes).
     * Nothing in a simulation.
     */
    public void addBattery(Telemetry telemetry) {
        double volts = batteryVolts();
        if (!Double.isNaN(volts)) {
            telemetry.addData("Battery", "%.2f V%s", volts, volts < controls.lowBattery ? "  LOW - change it" : "");
            if (BaygoDashboard.isRunning()) {
                BaygoDashboard.battery(volts);
                telemetry.addData("[Y] Battery number", BaygoDashboard.batteryInRobot());
            }
        }
    }

    /** What {@link #addPreMatchChecks} warns about, as text (empty when the robot is ready). */
    public List<String> preMatchProblems() {
        List<String> problems = new ArrayList<>();
        double volts = batteryVolts();
        if (!Double.isNaN(volts) && volts < controls.lowBattery) {
            problems.add(String.format(java.util.Locale.US,
                    "LOW BATTERY %.2f V (under %.1f V): put in a charged battery before the match", volts, controls.lowBattery));
        }
        problems.addAll(BaygoTelemetry.warnings(follower));
        for (String clash : buttonClashes()) {
            problems.add("Button clash: " + clash);
        }
        return problems;
    }

    /** Driver Station readout: pose, HIVE, shot, driving state. */
    public void addTelemetry(Telemetry telemetry) {
        Pose pose = follower.getPose();
        telemetry.addData("BAYGO", "%s | %s | %s left", alliance, follower.getMode(),
                teleOpTimer.isStarted() ? teleOpTimer.format() : "-");
        telemetry.addData("Robot", "x %.1f  y %.1f  heading %.1f deg", pose.x, pose.y, Math.toDegrees(pose.heading));
        ShotSolution shot = aiming.getShot();
        telemetry.addData("Aiming", "%s CELL (%s) - %s", aiming.getTargetCell(), Hive.halfName(aiming.getTargetCell()),
                aiming.isTargetUp() ? "UP" : "DOWN");
        telemetry.addData("HIVE", "%s CELL up (X = it tipped)", hive.getUpCell());
        telemetry.addData("To CELL", "%.1f in | field %.1f deg | turret %.1f deg",
                shot.distance, shot.fieldAngleDegrees(), shot.robotRelativeAngleDegrees());
        if (!Double.isNaN(shot.flywheelSpeed)) {
            telemetry.addData("Flywheel for this shot", "%.0f", shot.flywheelSpeed);
        }
        telemetry.addData("Shot", shootingAdvice());
        telemetry.addData("Drive", "%s%s%s%s%s%s%s", fieldCentric ? "field-centric" : "robot-centric",
                chip == CareChip.KARATE ? (stance ? " | KARATE stance" : " | KARATE") : "",
                slow ? (controls.baymax.personality ? " | SLOW (" + Baymax.NOT_FAST + ")" : " | SLOW") : "",
                aimChassis ? " | AIM" : "", snapActive ? " | SNAP" : "",
                autoDriving ? " | AUTO-DRIVE" : "", spotLock.isActive() && !stance ? " | " + spotLock.getState() : "");
        if (slipDetector.isSlipping() || slipDetector.getPowerScale() < 0.995) {
            telemetry.addData("Wheels", "%s | power %.0f%%", slipDetector.isSlipping()
                    ? String.format(Locale.US, "SLIPPING %.0f in/s", slipDetector.getSlip()) : "grip back",
                    slipDetector.getPowerScale() * 100);
        }
        telemetry.addData("Spot", spotLock.isActive() ? spotLock.describe() : spotButtonsHelp());
        for (String clash : buttonClashes()) {
            telemetry.addData("Button clash", clash);
        }
        if (isInLoadingZone()) {
            telemetry.addLine("In LOADING ZONE (PARK)");
        }
        if (taughtSlot >= 0 && follower.getClock().seconds() - taughtTime < 4) {
            telemetry.addData("Spot taught", "%s %s at %s%s", controls.lock.slot(taughtSlot).buttonName(),
                    "(spot " + (taughtSlot + 1) + ")", follower.getPose(), taughtSaved ? ", saved" : ", until the robot restarts");
        }
        if (controls.baymax.enabled) {
            baymax.addTelemetry(telemetry);
        } else {
            BaygoTelemetry.addWarnings(telemetry, follower);
        }
    }
}
