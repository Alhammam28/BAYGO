package com.baymax.baygo.follower;

import com.baymax.baygo.control.PIDFController;
import com.baymax.baygo.control.VectorPIDFController;
import com.baymax.baygo.drive.Drivetrain;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.Localizer;
import com.baymax.baygo.paths.Curve;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathCallback;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.util.Clock;

import java.util.List;

/**
 * The heart of BAYGO: follows paths in autonomous, holds positions, and drives in TeleOp.
 * Call {@link #update()} exactly once per loop.
 *
 * <p>While following a path, three pushes are combined every loop:
 * <ol>
 *     <li>correction: back onto the path (translational PIDF) plus a lean into curves (centripetal)</li>
 *     <li>drive: along the path, braking in time for sharp corners and for the end</li>
 *     <li>heading: turn toward the path's target heading (heading PIDF)</li>
 * </ol>
 * The drivetrain serves heading first, correction second, and gives drive the power that is left.
 */
public class Follower {
    public enum Mode {
        /** Motors off; position is still tracked. */
        IDLE,
        /** Following a path chain; {@link #isBusy()} is true. */
        FOLLOWING,
        /** Turning in place after {@link #turnTo(double)}; {@link #isBusy()} is true. */
        TURNING,
        /** Holding a pose, after a chain, after {@link #holdPoint(Pose)} or locked by {@link #lock(Pose)}. */
        HOLDING,
        /** Driver control. */
        TELEOP
    }

    /** Middle paths of a chain hand over to the next path this close to their end (inches). */
    private static final double HANDOVER_DISTANCE = 1.0;
    /** A robot that has stopped this close to a junction is handed over to the next path (inches). */
    private static final double STALLED_HANDOVER_DISTANCE = 3.0;
    /** A robot that has stopped this close to the end switches to point control, which pushes harder (inches). */
    private static final double STALLED_END_ZONE = 6.0;
    /** Near the end (see END_ZONE_FOR_TIME_LIMIT), the end phase lasts at most endTimeout plus this (seconds). */
    private static final double MAX_EXTRA_END_TIME = 1.5;
    /** The end-phase time limit only applies this close to the end (inches). */
    private static final double END_ZONE_FOR_TIME_LIMIT = 3.0;
    /** Turning slower than this counts as stopped (rad/s). */
    private static final double STOPPED_TURN_RATE = 0.1;
    /** Progress (inches) the robot must make within stuckTimeout to count as moving. */
    private static final double STUCK_PROGRESS = 1.0;
    /** Two update() calls closer than this (seconds) are the same loop: the second is ignored. */
    private static final double SAME_LOOP = 1e-4;
    /** A pose further out than this (inches) is garbage from the localizer (ESD, a bad read). */
    private static final double MAX_SANE_COORDINATE = 10000;
    /** This many garbage poses in a row: the position is unknown, so the motors stop. */
    private static final int BAD_POSES_BEFORE_STOP = 10;
    /** No FTC robot moves faster than this (in/s); a bigger step in one loop is a glitch. */
    private static final double MAX_PLAUSIBLE_SPEED = 150;
    private static final double JUMP_SLACK = 4;
    private static final double MAX_PLAUSIBLE_TURN_RATE = 15;
    private static final double JUMP_TURN_SLACK = 0.35;
    /** A jump confirmed by this many readings in a row is real (the localizer was reset), not a glitch. */
    private static final int JUMP_CONFIRM_LOOPS = 3;
    /** Gaps between updates longer than this (seconds) are not counted in the average loop time. */
    private static final double LONG_PAUSE = 0.5;

    private final Localizer localizer;
    private final Drivetrain drivetrain;
    private final FollowerConstants constants;
    private final Clock clock;

    private final VectorPIDFController translationalController;
    private final PIDFController headingController;
    private final PIDFController driveController;
    /** Two-stage PIDF: the fine controllers take over near the target when useFinePIDF is on. */
    private final VectorPIDFController translationalFineController;
    private final PIDFController headingFineController;
    private final PIDFController driveFineController;
    private boolean translationalFine;
    private boolean headingFine;
    private boolean driveFine;
    private final VectorPIDFController lockTranslationalController;
    private final PIDFController lockHeadingController;

    private Mode mode = Mode.IDLE;
    private int commandId;
    private Pose pose = Pose.ZERO;
    private Pose velocity = Pose.ZERO;
    private double lastUpdateTime = Double.NaN;
    private double loopTime;
    private double maxPower;

    private PathChain chain;
    private int pathIndex;
    private double currentT;
    private boolean holdEnd;
    private boolean reachedEnd;
    private double reachedEndTime;
    private double stoppedSince = Double.NaN;
    private double pathStartTime;
    /** When the current chain started (pathStartTime restarts at every path of the chain). */
    private double chainStartTime;
    /** The last few chains that ended, oldest first (the dashboard's test log reads them). */
    private final java.util.ArrayDeque<PathResult> pathResults = new java.util.ArrayDeque<>();
    private int pathResultCount;
    private boolean[] callbackDone = new boolean[0];
    private double[] cornerSpeeds = new double[0];
    private double lastHeadingGoal = Double.NaN;
    private double commandPowerLimit = 1;
    private boolean stuck;
    private double progressTime;
    private double progressRemaining;
    private double turnStartTime;

    private Pose holdTarget = Pose.ZERO;
    private boolean locked;
    /** Highest drive power allowed right now by the speed-up limit (0 to 1). */
    private double rampPower = 1;

    private Vector2d teleOpInput = Vector2d.ZERO;
    private double teleOpTurn;
    private boolean teleOpRobotCentric = true;
    private double teleOpMaxPower = 1;
    private double fieldCentricOffset;
    private boolean headingHold;
    private double heldHeading = Double.NaN;
    private double lastTurnTime;
    private double teleOpHeadingTarget = Double.NaN;
    private Vector2d facePoint;

    private boolean startingPoseSet;
    private boolean hasReading;
    private Pose jumpCandidate;
    private int jumpConfirmations;
    private int rejectedJumps;
    private double averageLoopTime;
    private int badPoseCount;
    private int badPosesInARow;
    private int duplicateUpdates;

    private Vector2d translationalError = Vector2d.ZERO;
    private double headingError;
    private double driveError;
    private double remainingDistance;

    public Follower(Localizer localizer, Drivetrain drivetrain, FollowerConstants constants) {
        this(localizer, drivetrain, constants, Clock.SYSTEM);
    }

    public Follower(Localizer localizer, Drivetrain drivetrain, FollowerConstants constants, Clock clock) {
        this.localizer = localizer;
        this.drivetrain = drivetrain;
        this.constants = constants;
        this.clock = clock;
        translationalController = new VectorPIDFController(constants.translational).setStaticRamp(0.25);
        headingController = new PIDFController(constants.heading).setStaticRamp(Math.toRadians(1));
        driveController = new PIDFController(constants.drive).setStaticRamp(0.5);
        translationalFineController = new VectorPIDFController(constants.translationalFine).setStaticRamp(0.25);
        headingFineController = new PIDFController(constants.headingFine).setStaticRamp(Math.toRadians(1));
        driveFineController = new PIDFController(constants.driveFine).setStaticRamp(0.5);
        lockTranslationalController = new VectorPIDFController(constants.lockTranslational).setStaticRamp(0.15);
        lockHeadingController = new PIDFController(constants.lockHeading).setStaticRamp(Math.toRadians(0.5));
        maxPower = 1.0;
    }

    // ------------------------------------------------------------------ pose

    /** Where the robot starts. Call it in init, after creating the follower. */
    public void setStartingPose(Pose startPose) {
        setPose(startPose);
    }

    /** Overrides the current pose, for example after seeing an AprilTag. */
    public void setPose(Pose newPose) {
        localizer.setPose(newPose);
        pose = newPose;
        velocity = Pose.ZERO;
        startingPoseSet = true;
        hasReading = true;
        jumpCandidate = null;
    }

    /** False until setStartingPose (or setPose) is called: the robot then thinks it is at (0, 0). */
    public boolean isStartingPoseSet() {
        return startingPoseSet;
    }

    public Pose getPose() {
        return pose;
    }

    /** Field-relative velocity: inches per second and radians per second. */
    public Pose getVelocity() {
        return velocity;
    }

    // ------------------------------------------------------------------ main loop

    /** Reads the localizer and drives the motors. Call exactly once per loop. */
    public void update() {
        double now = clock.seconds();
        if (!Double.isNaN(lastUpdateTime) && now - lastUpdateTime < SAME_LOOP) {
            // Called twice in the same loop (a common mistake): a second update would only add noise.
            duplicateUpdates++;
            return;
        }
        double dt = Double.isNaN(lastUpdateTime) ? 0.02 : MathUtil.clamp(now - lastUpdateTime, 1e-3, 0.1);
        loopTime = Double.isNaN(lastUpdateTime) ? 0 : now - lastUpdateTime;
        if (loopTime < LONG_PAUSE) {
            // A long pause is the OpMode doing something else on purpose, not a slow loop.
            averageLoopTime = averageLoopTime == 0 ? loopTime : averageLoopTime * 0.95 + loopTime * 0.05;
        }
        lastUpdateTime = now;

        localizer.update();
        Pose measured = localizer.getPose();
        if (acceptReading(measured, Math.max(dt, loopTime))) {
            badPosesInARow = 0;
            pose = measured;
            Pose measuredVelocity = localizer.getVelocity();
            velocity = isSane(measuredVelocity) ? measuredVelocity : Pose.ZERO;
        } else {
            // Garbage from the localizer (ESD, a bad I2C read): keep the last good pose for a few
            // loops; if it lasts, the position is unknown and the motors stop instead of guessing.
            badPoseCount++;
            badPosesInARow++;
            if (badPosesInARow >= BAD_POSES_BEFORE_STOP) {
                drivetrain.stop();
                return;
            }
        }

        switch (mode) {
            case FOLLOWING:
                updateFollowing(now, dt);
                break;
            case TURNING:
                updateTurning(now, dt);
                break;
            case HOLDING:
                if (locked) {
                    holdLocked(dt);
                } else {
                    holdPose(holdTarget, dt, powerLimit());
                }
                break;
            case TELEOP:
                updateTeleOp(now, dt);
                break;
            default:
                break;
        }
    }

    // ------------------------------------------------------------------ autonomous

    /** Follows a chain and keeps holding its end pose afterwards. */
    public void followPath(PathChain pathChain) {
        followPath(pathChain, true);
    }

    /** @param holdEnd true: hold the final pose after arriving; false: turn the motors off */
    public void followPath(PathChain pathChain, boolean holdEnd) {
        followPath(pathChain, 1.0, holdEnd);
    }

    /** Follows a chain with a power limit (0 to 1) for this command only. */
    public void followPath(PathChain pathChain, double maxPowerForThisPath, boolean holdEnd) {
        commandId++;
        locked = false;
        rampPower = Math.min(1, Math.hypot(velocity.x, velocity.y) / Math.max(1, constants.maxVelocity));
        chain = pathChain;
        this.holdEnd = holdEnd;
        commandPowerLimit = MathUtil.clamp(maxPowerForThisPath, 0, 1);
        pathIndex = 0;
        currentT = Double.NaN;
        reachedEnd = false;
        stuck = false;
        callbackDone = new boolean[pathChain.getCallbacks().size()];
        cornerSpeeds = cornerSpeedLimits(pathChain);
        double now = clock.seconds();
        pathStartTime = now;
        chainStartTime = now;
        progressTime = now;
        progressRemaining = Double.POSITIVE_INFINITY;
        resetControllers();
        mode = Mode.FOLLOWING;
    }

    public void followPath(Path path) {
        followPath(PathChain.of(path), true);
    }

    public void followPath(Path path, boolean holdEnd) {
        followPath(PathChain.of(path), holdEnd);
    }

    /** Holds {@code target} with the translational and heading controllers. */
    public void holdPoint(Pose target) {
        commandId++;
        locked = false;
        chain = null;
        commandPowerLimit = 1;
        holdTarget = target;
        resetControllers();
        mode = Mode.HOLDING;
    }

    /** Turns in place to a field heading (radians), the short way round. Busy until the turn is done. */
    public void turnTo(double heading) {
        commandId++;
        locked = false;
        chain = null;
        commandPowerLimit = 1;
        holdTarget = new Pose(pose.x, pose.y, heading);
        turnStartTime = clock.seconds();
        resetControllers();
        mode = Mode.TURNING;
    }

    public void turnToDegrees(double degrees) {
        turnTo(Math.toRadians(degrees));
    }

    /** Turns by an angle relative to the current heading (radians, counter-clockwise positive). */
    public void turn(double radians) {
        turnTo(MathUtil.normalizeAngle(pose.heading + radians));
    }

    public void turnDegrees(double degrees) {
        turn(Math.toRadians(degrees));
    }

    /**
     * Locks the robot on {@code target}: like {@link #holdPoint(Pose)}, but with the stiffer
     * FollowerConstants.lockTranslational / lockHeading gains and up to lockMaxPower, so it pushes
     * back hard when another robot shoves it. Stays locked until the next command.
     */
    public void lock(Pose target) {
        holdPoint(target);
        locked = true;
    }

    /** Locks the robot right where it is. */
    public void lockHere() {
        lock(pose);
    }

    /** True while {@link #lock(Pose)} is holding the robot. */
    public boolean isLocked() {
        return locked && mode == Mode.HOLDING;
    }

    /** The pose being held (after a chain, holdPoint or lock). */
    public Pose getHoldTarget() {
        return holdTarget;
    }

    /** True if the last path was abandoned because the robot stopped making progress. */
    public boolean wasStuck() {
        return stuck;
    }

    /** Stops following or holding and turns the motors off. */
    public void breakFollowing() {
        commandId++;
        locked = false;
        chain = null;
        mode = Mode.IDLE;
        drivetrain.stop();
    }

    /** True while a path is being followed or a turn is running. Holding a pose afterwards does not count. */
    public boolean isBusy() {
        return mode == Mode.FOLLOWING || mode == Mode.TURNING;
    }

    /** Starts a new chain from the robot's current pose. */
    public PathBuilder pathBuilder() {
        return new PathBuilder(pose);
    }

    /** Straight line from where the robot is now to {@code target}. */
    public PathChain pathTo(Pose target) {
        return pathBuilder().lineTo(target).build();
    }

    /** Power limit for following and holding (0 to 1), on top of {@link FollowerConstants#maxPower}. */
    public void setMaxPower(double power) {
        maxPower = MathUtil.clamp(power, 0, 1);
    }

    /** The lower of the code limit and the constants limit (read live, so the dashboard can change it). */
    private double powerLimit() {
        return Math.min(maxPower, MathUtil.clamp(constants.maxPower, 0, 1));
    }

    private void updateFollowing(double now, double dt) {
        int command = commandId;
        PathChain activeChain = chain;
        Vector2d position = pose.position();
        Path path = activeChain.getPath(pathIndex);
        Curve curve = path.getCurve();
        currentT = curve.closestT(position, currentT);
        double remainingOnPath = curve.length() - curve.lengthAt(currentT);
        boolean stopped = isNearlyStopped();

        while (pathIndex < activeChain.size() - 1
                && (currentT >= constants.endT
                || remainingOnPath < HANDOVER_DISTANCE
                || (stopped && remainingOnPath < STALLED_HANDOVER_DISTANCE))) {
            pathIndex++;
            pathStartTime = now;
            path = activeChain.getPath(pathIndex);
            curve = path.getCurve();
            currentT = curve.closestT(position, 0);
            remainingOnPath = curve.length() - curve.lengthAt(currentT);
        }

        runCallbacks(activeChain, now, position);
        if (command != commandId) {
            return;
        }

        double powerLimit = Math.min(powerLimit(), commandPowerLimit);
        if (!Double.isNaN(path.getMaxPower())) {
            powerLimit = Math.min(powerLimit, path.getMaxPower());
        }
        Path finalPath = activeChain.getPath(activeChain.size() - 1);
        double positionTolerance = valueOr(finalPath.getEndPositionTolerance(), constants.endPositionTolerance);
        double headingTolerance = valueOr(finalPath.getEndHeadingTolerance(), constants.endHeadingTolerance);
        double endTimeout = valueOr(finalPath.getEndTimeout(), constants.endTimeout);
        boolean lastPath = pathIndex == activeChain.size() - 1;
        if (lastPath && !reachedEnd
                && (currentT >= constants.endT
                || remainingOnPath < positionTolerance
                || (stopped && remainingOnPath < STALLED_END_ZONE))) {
            reachedEnd = true;
            reachedEndTime = now;
            stoppedSince = Double.NaN;
        }

        if (reachedEnd) {
            // End phase: point control onto the end pose. Done when settled, when the robot has
            // stopped making progress for endTimeout, or after a hard time limit.
            Pose endPose = path.getEndPose();
            holdPose(endPose, dt, powerLimit);
            if (!stopped) {
                stoppedSince = Double.NaN;
            } else if (Double.isNaN(stoppedSince)) {
                stoppedSince = now;
            }
            boolean gaveUp = !Double.isNaN(stoppedSince) && now - stoppedSince > endTimeout;
            boolean tooLong = now - reachedEndTime > endTimeout + MAX_EXTRA_END_TIME
                    && endPose.distanceTo(pose) < END_ZONE_FOR_TIME_LIMIT;
            boolean settled = isSettledAt(endPose, positionTolerance, headingTolerance);
            if (settled || gaveUp || tooLong) {
                recordResult(activeChain, endPose, now, settled ? PathResult.Ending.SETTLED : PathResult.Ending.GAVE_UP);
                finishChain(activeChain, endPose);
            }
            return;
        }

        Vector2d tangent = curve.tangent(currentT);
        Vector2d fieldVelocity = new Vector2d(velocity.x, velocity.y);
        double alongSpeed = fieldVelocity.dot(tangent);

        // 1. Correction: pull back onto the path and damp sideways motion.
        Vector2d offPath = curve.point(currentT).minus(position);
        Vector2d sidewaysVelocity = fieldVelocity.minus(tangent.times(alongSpeed));
        Vector2d correction = translational(offPath).calculate(offPath, sidewaysVelocity.times(-1), dt);

        // 2. Centripetal: lean into curves so speed does not throw the robot outward.
        double centripetal = constants.centripetalScaling * curve.curvature(currentT) * alongSpeed * alongSpeed;
        centripetal = MathUtil.clamp(centripetal, -powerLimit, powerLimit);
        correction = correction.plus(tangent.perpendicular().times(centripetal));

        // 3. Drive: along the path, braking in time for sharp corners and the end of the chain.
        remainingDistance = remainingOnPath + activeChain.lengthAfter(pathIndex);
        if (madeNoProgress(now)) {
            // Blocked (another robot, a wall...): stop fighting and let the routine move on.
            stuck = true;
            holdTarget = pose;
            mode = Mode.HOLDING;
            recordResult(activeChain, activeChain.getEndPose(), now, PathResult.Ending.STUCK);
            return;
        }
        driveError = distanceBeforeBraking(activeChain, path, remainingOnPath, alongSpeed);
        double drivePower = MathUtil.clamp(drive(driveError).calculate(driveError, dt), -powerLimit, powerLimit);
        drivePower = limitSpeedUp(drivePower, alongSpeed, path, dt);

        double turn = headingPower(path.getHeadingGoal(currentT), dt);
        translationalError = offPath;
        sendToDrivetrain(correction, tangent.times(drivePower), turn, powerLimit);
    }

    /** Distance the robot can still drive before it must brake for a corner or for the end. */
    private double distanceBeforeBraking(PathChain activeChain, Path path, double remainingOnPath, double alongSpeed) {
        double strength = valueOr(path.getBrakingStrength(), constants.brakingStrength);
        double deceleration = Math.max(1e-3, constants.brakingDeceleration * strength);
        double signedSpeedSquared = alongSpeed * Math.abs(alongSpeed);
        double distanceToJunction = remainingOnPath;
        double result = Double.POSITIVE_INFINITY;
        for (int i = pathIndex; i < activeChain.size(); i++) {
            double allowedSpeed = cornerSpeeds[i];
            if (allowedSpeed < Double.POSITIVE_INFINITY) {
                double brakingDistance = (signedSpeedSquared - allowedSpeed * allowedSpeed) / (2 * deceleration);
                result = Math.min(result, distanceToJunction - brakingDistance);
            }
            if (i + 1 < activeChain.size()) {
                distanceToJunction += activeChain.getPath(i + 1).length();
            }
        }
        return result;
    }

    /** Allowed speed at the end of each path: full speed through smooth joins, slower at sharp corners. */
    private double[] cornerSpeedLimits(PathChain pathChain) {
        int count = pathChain.size();
        double[] limits = new double[count];
        for (int i = 0; i < count - 1; i++) {
            Vector2d exit = pathChain.getPath(i).getCurve().tangent(1);
            Vector2d entry = pathChain.getPath(i + 1).getCurve().tangent(0);
            double alignment = Math.max(0, exit.dot(entry));
            if (!constants.slowDownForCorners || alignment > 0.999) {
                limits[i] = Double.POSITIVE_INFINITY;
            } else {
                limits[i] = constants.maxVelocity * alignment * alignment;
            }
        }
        limits[count - 1] = 0;
        return limits;
    }

    private void runCallbacks(PathChain activeChain, double now, Vector2d position) {
        int command = commandId;
        List<PathCallback> callbacks = activeChain.getCallbacks();
        for (int i = 0; i < callbacks.size(); i++) {
            if (!callbackDone[i] && callbacks.get(i).isDue(pathIndex, currentT, now - pathStartTime, position)) {
                callbackDone[i] = true;
                callbacks.get(i).run();
                if (command != commandId) {
                    return;
                }
            }
        }
    }

    /** Keeps how the chain ended (last 20). */
    private void recordResult(PathChain endedChain, Pose target, double now, PathResult.Ending ending) {
        pathResultCount++;
        pathResults.addLast(new PathResult(endedChain.getName(), pathResultCount, target, pose,
                MathUtil.angleDifference(target.heading, pose.heading), now - chainStartTime, ending, now));
        while (pathResults.size() > 20) {
            pathResults.removeFirst();
        }
    }

    private void finishChain(PathChain finishedChain, Pose endPose) {
        int command = commandId;
        List<PathCallback> callbacks = finishedChain.getCallbacks();
        for (int i = 0; i < callbacks.size(); i++) {
            if (!callbackDone[i] && callbacks.get(i).runsAtFinish()) {
                callbackDone[i] = true;
                callbacks.get(i).run();
                if (command != commandId) {
                    return;
                }
            }
        }
        if (holdEnd) {
            holdTarget = endPose;
            mode = Mode.HOLDING;
        } else {
            chain = null;
            mode = Mode.IDLE;
            drivetrain.stop();
        }
    }

    /** Point control: drive to {@code target} and face its heading. */
    private void holdPose(Pose target, double dt, double powerLimit) {
        Vector2d error = target.position().minus(pose.position());
        Vector2d fieldVelocity = new Vector2d(velocity.x, velocity.y);
        Vector2d correction = translational(error).calculate(error, fieldVelocity.times(-1), dt);
        double turn = headingPower(target.heading, dt);
        translationalError = error;
        remainingDistance = error.norm();
        driveError = 0;
        sendToDrivetrain(correction, Vector2d.ZERO, turn, powerLimit);
    }

    /**
     * Speed-up limit: the drive power along the path may only grow by maxAcceleration / maxVelocity
     * per second. It never drops below the robot's current speed, and braking is not limited.
     */
    private double limitSpeedUp(double drivePower, double alongSpeed, Path path, double dt) {
        double acceleration = valueOr(path.getMaxAcceleration(), constants.maxAcceleration);
        if (!(acceleration > 0) || Double.isInfinite(acceleration)) {
            rampPower = 1;
            return drivePower;
        }
        double topSpeed = Math.max(1, constants.maxVelocity);
        double currentSpeed = Math.min(1, Math.abs(alongSpeed) / topSpeed);
        rampPower = Math.min(1, Math.max(rampPower, currentSpeed) + acceleration / topSpeed * dt);
        return Math.min(drivePower, rampPower);
    }

    /** Lock: hold holdTarget with the stiff lock gains, up to lockMaxPower. */
    private void holdLocked(double dt) {
        Vector2d error = holdTarget.position().minus(pose.position());
        Vector2d fieldVelocity = new Vector2d(velocity.x, velocity.y);
        Vector2d correction = lockTranslationalController.calculate(error, fieldVelocity.times(-1), dt);
        headingError = MathUtil.angleDifference(holdTarget.heading, pose.heading);
        double turn = lockHeadingController.calculate(headingError, -velocity.heading, dt);
        lastHeadingGoal = holdTarget.heading;
        translationalError = error;
        remainingDistance = error.norm();
        driveError = 0;
        double limit = Math.min(maxPower, MathUtil.clamp(constants.lockMaxPower, 0, 1));
        sendToDrivetrain(correction, Vector2d.ZERO, turn, limit);
    }

    private double headingPower(double goal, double dt) {
        double goalRate = Double.isNaN(lastHeadingGoal) ? 0 : MathUtil.angleDifference(goal, lastHeadingGoal) / dt;
        lastHeadingGoal = goal;
        headingError = MathUtil.angleDifference(goal, pose.heading);
        return heading(headingError).calculate(headingError, goalRate - velocity.heading, dt);
    }

    private boolean isNearlyStopped() {
        double speed = Math.sqrt(velocity.x * velocity.x + velocity.y * velocity.y);
        return speed < constants.endVelocityTolerance && Math.abs(velocity.heading) < STOPPED_TURN_RATE;
    }

    private boolean isSettledAt(Pose target, double positionTolerance, double headingTolerance) {
        double speed = Math.sqrt(velocity.x * velocity.x + velocity.y * velocity.y);
        return target.distanceTo(pose) < positionTolerance
                && Math.abs(MathUtil.angleDifference(target.heading, pose.heading)) < headingTolerance
                && speed < constants.endVelocityTolerance;
    }

    private boolean madeNoProgress(double now) {
        if (constants.stuckTimeout <= 0) {
            return false;
        }
        if (remainingDistance < progressRemaining - STUCK_PROGRESS) {
            progressRemaining = remainingDistance;
            progressTime = now;
            return false;
        }
        return now - progressTime > constants.stuckTimeout;
    }

    private void updateTurning(double now, double dt) {
        holdPose(holdTarget, dt, powerLimit());
        boolean aligned = Math.abs(headingError) < constants.endHeadingTolerance
                && Math.abs(velocity.heading) < STOPPED_TURN_RATE;
        if (aligned || now - turnStartTime > constants.maxTurnTime) {
            mode = Mode.HOLDING;
        }
    }

    /**
     * Garbage filter for the localizer: NaN, infinite or absurd readings are refused, and so is a
     * jump the robot cannot make in one loop, unless the next readings confirm it (then the pose
     * really changed, for example the localizer was reset by hand).
     */
    private boolean acceptReading(Pose measured, double dt) {
        if (!isSane(measured)) {
            jumpCandidate = null;
            return false;
        }
        if (!hasReading) {
            hasReading = true;
            return true;
        }
        if (isPlausibleStep(pose, measured, dt)) {
            jumpCandidate = null;
            return true;
        }
        jumpConfirmations = jumpCandidate != null && isPlausibleStep(jumpCandidate, measured, dt) ? jumpConfirmations + 1 : 1;
        jumpCandidate = measured;
        if (jumpConfirmations >= JUMP_CONFIRM_LOOPS) {
            jumpCandidate = null;
            return true;
        }
        rejectedJumps++;
        return false;
    }

    private static boolean isPlausibleStep(Pose from, Pose to, double dt) {
        return from.distanceTo(to) <= JUMP_SLACK + MAX_PLAUSIBLE_SPEED * dt
                && Math.abs(MathUtil.angleDifference(to.heading, from.heading)) <= JUMP_TURN_SLACK + MAX_PLAUSIBLE_TURN_RATE * dt;
    }

    private static boolean isSane(Pose candidate) {
        return candidate != null
                && Double.isFinite(candidate.x) && Double.isFinite(candidate.y) && Double.isFinite(candidate.heading)
                && Math.abs(candidate.x) < MAX_SANE_COORDINATE && Math.abs(candidate.y) < MAX_SANE_COORDINATE;
    }

    private static double valueOr(double value, double fallback) {
        return Double.isNaN(value) ? fallback : value;
    }

    private void sendToDrivetrain(Vector2d fieldCorrection, Vector2d fieldDrive, double turn, double powerLimit) {
        double toRobot = -pose.heading;
        drivetrain.runFollower(fieldCorrection.rotate(toRobot), fieldDrive.rotate(toRobot), turn, powerLimit);
    }

    /**
     * Two-stage PIDF (like Pedro's secondary PIDF): with useFinePIDF on, the fine gains take over
     * once the error is small, for a stiffer, more precise finish. A controller that takes over
     * starts with an empty integral.
     */
    private VectorPIDFController translational(Vector2d error) {
        boolean fine = constants.useFinePIDF && error.norm() < constants.fineTranslationalBelow;
        if (fine != translationalFine) {
            translationalFine = fine;
            (fine ? translationalFineController : translationalController).reset();
        }
        return fine ? translationalFineController : translationalController;
    }

    private PIDFController heading(double error) {
        boolean fine = constants.useFinePIDF && Math.abs(error) < constants.fineHeadingBelow;
        if (fine != headingFine) {
            headingFine = fine;
            (fine ? headingFineController : headingController).reset();
        }
        return fine ? headingFineController : headingController;
    }

    private PIDFController drive(double error) {
        boolean fine = constants.useFinePIDF && Math.abs(error) < constants.fineDriveBelow;
        if (fine != driveFine) {
            driveFine = fine;
            (fine ? driveFineController : driveController).reset();
        }
        return fine ? driveFineController : driveController;
    }

    private void resetControllers() {
        translationalController.reset();
        headingController.reset();
        driveController.reset();
        translationalFineController.reset();
        headingFineController.reset();
        driveFineController.reset();
        lockTranslationalController.reset();
        lockHeadingController.reset();
        lastHeadingGoal = Double.NaN;
    }

    // ------------------------------------------------------------------ TeleOp

    /** Switches to driver control. Call it in start() of a TeleOp, or after an auto-drive. */
    public void startTeleOpDrive() {
        commandId++;
        locked = false;
        chain = null;
        commandPowerLimit = 1;
        resetControllers();
        heldHeading = Double.NaN;
        lastTurnTime = clock.seconds();
        mode = Mode.TELEOP;
    }

    /**
     * Driver input, each from -1 to 1. Typical call:
     * {@code setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, false)}
     *
     * @param forward      forward (+) or backward (-)
     * @param left         left (+) or right (-)
     * @param turn         counter-clockwise (+) or clockwise (-)
     * @param robotCentric true: relative to the robot; false: relative to the driver (field-centric)
     */
    public void setTeleOpDrive(double forward, double left, double turn, boolean robotCentric) {
        teleOpInput = new Vector2d(forward, left);
        teleOpTurn = turn;
        teleOpRobotCentric = robotCentric;
    }

    /** Speed limit for TeleOp, for example 0.4 for a slow mode. */
    public void setTeleOpMaxPower(double power) {
        teleOpMaxPower = MathUtil.clamp(power, 0, 1);
    }

    /** Keeps the robot on its heading when the driver is not turning (fights bumps and drift). */
    public void setHeadingHold(boolean enabled) {
        headingHold = enabled;
        heldHeading = Double.NaN;
    }

    /** Turns the robot to {@code heading} (radians) until cleared. Turning the stick still overrides. */
    public void setTeleOpHeadingTarget(double heading) {
        teleOpHeadingTarget = heading;
        facePoint = null;
    }

    /** Keeps the robot facing a field point, for example the goal. Turning the stick still overrides. */
    public void faceTowards(Vector2d point) {
        facePoint = point;
        teleOpHeadingTarget = Double.NaN;
    }

    public void clearHeadingTarget() {
        teleOpHeadingTarget = Double.NaN;
        facePoint = null;
    }

    /** Field-centric: from now on, pushing the stick forward drives the way the robot faces now. */
    public void resetFieldCentricHeading() {
        fieldCentricOffset = pose.heading;
    }

    /** Field-centric: pushing the stick forward drives along this field heading (radians). */
    public void setFieldCentricOffset(double heading) {
        fieldCentricOffset = heading;
    }

    private void updateTeleOp(double now, double dt) {
        Vector2d translation = teleOpRobotCentric
                ? teleOpInput
                : teleOpInput.rotate(fieldCentricOffset - pose.heading);

        double turn = teleOpTurn;
        double target = Double.NaN;
        if (Math.abs(teleOpTurn) > constants.turnDeadband) {
            lastTurnTime = now;
            heldHeading = Double.NaN;
        } else if (facePoint != null) {
            target = facePoint.minus(pose.position()).angle();
        } else if (!Double.isNaN(teleOpHeadingTarget)) {
            target = teleOpHeadingTarget;
        } else if (headingHold) {
            boolean settled = now - lastTurnTime > constants.headingHoldDelay
                    || Math.abs(velocity.heading) < STOPPED_TURN_RATE;
            if (!Double.isNaN(heldHeading) || settled) {
                if (Double.isNaN(heldHeading)) {
                    heldHeading = pose.heading;
                }
                target = heldHeading;
            } else {
                // The turn stick was just let go: brake the spin, then hold wherever it stops.
                turn = MathUtil.clamp(-constants.turnBrake * velocity.heading, -1, 1);
            }
        }

        if (Double.isNaN(target)) {
            lastHeadingGoal = Double.NaN;
            headingError = 0;
        } else {
            turn = headingPower(target, dt);
        }
        drivetrain.runTeleOp(translation, turn, teleOpMaxPower);
    }

    // ------------------------------------------------------------------ information

    public Mode getMode() {
        return mode;
    }

    /** Changes with every new command (path, hold, lock, turn, TeleOp, stop): tells helpers their command was replaced. */
    public int getCommandId() {
        return commandId;
    }

    /** The time source this follower runs on (simulated time in tests and simulations). */
    public Clock getClock() {
        return clock;
    }

    public PathChain getCurrentChain() {
        return chain;
    }

    public int getCurrentPathIndex() {
        return pathIndex;
    }

    /** Parameter (0 to 1) of the closest point on the current path. */
    public double getCurrentT() {
        return currentT;
    }

    /** Vector from the robot to where it should be (inches). */
    public Vector2d getTranslationalError() {
        return translationalError;
    }

    /** Heading error in radians. */
    public double getHeadingError() {
        return headingError;
    }

    /** Distance left before braking must start (inches). */
    public double getDriveError() {
        return driveError;
    }

    /** Distance left to the end of the chain, or to the held point (inches). */
    public double getRemainingDistance() {
        return remainingDistance;
    }

    /** Chains that ended so far (settled, gave up or stuck); counts up from 0. */
    public int getPathResultCount() {
        return pathResultCount;
    }

    /** How the last chain ended, or null before the first one ended. */
    public PathResult getLastPathResult() {
        return pathResults.peekLast();
    }

    /** The last 20 chains that ended, oldest first. */
    public List<PathResult> getPathResults() {
        return new java.util.ArrayList<>(pathResults);
    }

    /** Readings that jumped further than the robot can move in one loop and were thrown away. */
    public int getRejectedJumpCount() {
        return rejectedJumps;
    }

    /** Smoothed loop time (seconds): a slow loop makes every controller worse. */
    public double getAverageLoopTime() {
        return averageLoopTime;
    }

    /** Localizer readings thrown away as garbage (NaN, infinite, absurd or impossible jumps). Should stay 0. */
    public int getBadPoseCount() {
        return badPoseCount;
    }

    /** True while the localizer keeps returning garbage and the motors are stopped for safety. */
    public boolean isPoseLost() {
        return badPosesInARow >= BAD_POSES_BEFORE_STOP;
    }

    /** Extra update() calls in the same loop that were ignored. Should stay 0: call update() once per loop. */
    public int getDuplicateUpdateCount() {
        return duplicateUpdates;
    }

    /** Time between the last two calls to {@link #update()} (seconds). */
    public double getLoopTime() {
        return loopTime;
    }

    public Localizer getLocalizer() {
        return localizer;
    }

    public Drivetrain getDrivetrain() {
        return drivetrain;
    }

    public FollowerConstants getConstants() {
        return constants;
    }
}
