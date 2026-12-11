package com.baymax.baygo.tuning;

import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.drive.Drivetrain;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Tunes the follower on the robot by itself, one controller after the other, and keeps improving
 * each one until it stops getting better:
 * <ol>
 *     <li>FRICTION: F, the smallest power that moves the robot and turns it (short pushes, halving
 *     the gap between "moved" and "did not move", each push followed by one back).</li>
 *     <li>HEADING: heading P and D, from turns in place, there and back.</li>
 *     <li>TRANSLATIONAL: translational P and D, from side steps, there and back.</li>
 *     <li>DRIVE: drive P and D, from straight runs, forward and back.</li>
 *     <li>LOCK: the spot lock gains, by the relay method ({@link LockAutoTuner}, like BAYGO 12).</li>
 * </ol>
 * HEADING, TRANSLATIONAL and DRIVE first measure the gains the robot has now, then try them a bit
 * higher and lower (a pattern search) and keep a try only when the move clearly got better: faster,
 * with less overshoot and a smaller error at the end. Between tries the robot drives back to where
 * it started. A stage ends when the steps get small or after {@link Settings#maxTries} tries, and
 * leaves the best gains in place before the next stage starts. Moves that run away (much further
 * than asked) stop at once and the best gains come back.
 * <pre>
 * FollowerAutoTuner tuner = new FollowerAutoTuner(follower, settings);
 * tuner.start(clock.seconds());
 * while (tuner.update(clock.seconds()) is not DONE or FAILED) { telemetry... }   // calls follower.update()
 * tuner.getChanges();   // "heading/p" -&gt; 2.1 ... (the FollowerConstants are already changed)
 * </pre>
 * Run "Auto-Tune Drive" (BAYGO 8) first: the drive tests use maxVelocity and brakingDeceleration.
 * The robot needs about 4 ft of clear floor in front of it and 1 ft on each side. Two-stage (fine)
 * PIDF is switched off during the tests and switched back on at the end; the fine gains are not
 * changed except for their F. On the robot: TeamCode "BAYGO 15 - Auto-Tune Follower".
 */
public final class FollowerAutoTuner {
    public enum Stage {
        IDLE, FRICTION, HEADING, TRANSLATIONAL, DRIVE, LOCK, DONE, FAILED
    }

    /** What to tune and how big the test moves are. Tunable on the dashboard ("Auto-Tune"). */
    public static class Settings {
        @Tune(help = "Measure F: the smallest power that moves and turns the robot")
        public boolean tuneFriction = true;
        @Tune(help = "Tune heading P and D (turns in place)")
        public boolean tuneHeading = true;
        @Tune(help = "Tune translational P and D (side steps)")
        public boolean tuneTranslational = true;
        @Tune(help = "Tune drive P and D (straight runs forward and back)")
        public boolean tuneDrive = true;
        @Tune(help = "Tune the spot lock gains at the end (relay method)")
        public boolean tuneLock = true;
        @Tune(degrees = true, min = 0.35, max = 3.15, step = 0.0873, help = "Turn size for the heading tests")
        public double turnStep = Math.toRadians(90);
        @Tune(min = 3, max = 24, step = 1, help = "Side step for the translational tests (in)")
        public double sideStep = 8;
        @Tune(min = 12, max = 96, step = 2, help = "Straight run for the drive tests (in)")
        public double driveDistance = 36;
        @Tune(min = 4, max = 40, step = 1, help = "Tries per stage at most (each try is a move there and back)")
        public int maxTries = 16;
        @Tune(min = 0, max = 0.2, step = 0.01, help = "A try must be this much better to count (0.03 = 3 %)")
        public double minImprovement = 0.03;
        @Tune(min = 10, max = 120, step = 2, help = "Stop a move if the robot goes further than this from its start (in)")
        public double maxTravel = 30;
        @Tune(min = 0.3, max = 2, step = 0.1, help = "F test: seconds of each push")
        public double frictionPushSeconds = 0.8;
        @Tune(min = 1, max = 5, step = 0.25, help = "Seconds measured for each turn")
        public double turnSeconds = 2.0;
        @Tune(min = 1, max = 5, step = 0.25, help = "Seconds measured for each side step")
        public double stepSeconds = 2.5;
        @Tune(min = 2, max = 60, step = 1, help = "Stop everything after this many minutes")
        public double maxMinutes = 15;
    }

    /** What one stage did. */
    public static final class StageResult {
        public final Stage stage;
        public final boolean ok;
        /** Cost of the gains at the start and of the best gains (lower is better); NaN for FRICTION and LOCK. */
        public final double startCost;
        public final double bestCost;
        public final int tries;
        public final String before;
        public final String after;
        public final String note;

        StageResult(Stage stage, boolean ok, double startCost, double bestCost, int tries, String before, String after, String note) {
            this.stage = stage;
            this.ok = ok;
            this.startCost = startCost;
            this.bestCost = bestCost;
            this.tries = tries;
            this.before = before;
            this.after = after;
            this.note = note;
        }

        /** 0.4 = the cost went down by 40 %. */
        public double improvement() {
            return startCost > 0 && !Double.isNaN(bestCost) ? 1 - bestCost / startCost : 0;
        }

        @Override
        public String toString() {
            String gain = Double.isNaN(startCost) ? "" : String.format(Locale.US, " (%.0f %% better in %d tries)", 100 * improvement(), tries);
            return stage + (ok ? ": " : " FAILED: ") + before + " -> " + after + gain + (note.isEmpty() ? "" : " - " + note);
        }
    }

    /** A move that ran away counts this much (normal moves cost about 0.05 to 5). */
    private static final double RUNAWAY_COST = 100;
    /** A push that moved the robot further than this (in), or turned it more than FRICTION_TURN, moved it. */
    private static final double FRICTION_MOVE = 0.15;
    private static final double FRICTION_TURN = Math.toRadians(0.75);
    /** First push; if that does not move it, one more at the maximum, then the test gives up. */
    private static final double FRICTION_FIRST_POWER = 0.25;
    private static final double FRICTION_MAX_POWER = 0.5;
    /** The search stops when "moved" and "did not move" are this close (power). */
    private static final double FRICTION_RESOLUTION = 0.008;
    private static final double FRICTION_REST = 0.4;
    /** F is set a little under the power that started the robot, so it never twitches by itself. */
    private static final double FRICTION_SHARE = 0.85;
    private static final double MAX_F = 0.3;
    private static final double REST_SECONDS = 0.7;
    private static final double RECENTER_TIMEOUT = 3.0;
    private static final double DRIVE_HOLD_AFTER_FINISH = 0.35;
    private static final int MAX_RUNAWAYS = 4;
    /** P moves at most this many times up or down in one run. */
    private static final double MAX_CHANGE = 10;

    private final Follower follower;
    private final FollowerConstants constants;
    private final Drivetrain drivetrain;
    private final Settings settings;

    private Stage stage = Stage.IDLE;
    private final List<Stage> plan = new ArrayList<>();
    private int planIndex;
    private String message = "not started";
    private Pose origin = Pose.ZERO;
    private double startTime;
    private boolean savedUseFine;
    private final List<StageResult> results = new ArrayList<>();
    private final Map<String, Double> changes = new LinkedHashMap<>();

    // FRICTION: per axis (drive, then turn) a search between a power that did not move the robot
    // (low) and one that did (high); each push out is followed by the same push back.
    private boolean frictionTurning;
    private int frictionPhase;
    private double phaseStart;
    private double frictionLow;
    private double frictionHigh;
    private double frictionPower;
    private boolean frictionMoved;
    private Pose pushStart = Pose.ZERO;
    private double frictionDrive = Double.NaN;
    private double frictionTurn = Double.NaN;

    // HEADING, TRANSLATIONAL, DRIVE
    private PatternSearch search;
    private PIDFCoefficients gains;
    private String gainsName;
    private String gainsBefore;
    private double[] trying;
    private int tries;
    private int runaways;
    private int trial;
    private double costSum;
    private boolean recentering;
    private double recenterStart;
    private double trialStart;
    private double lastSampleTime;
    private double trialHeading;
    private Pose trialTarget = Pose.ZERO;
    private Vector2d trialDirection = new Vector2d(1, 0);
    private double stepSize = 1;
    private double startSign = 1;
    private double itae;
    private double overshoot;
    private double lastError;
    private boolean finished;
    private double finishTime;
    private double finishError;
    private boolean runaway;
    private double settleSpeed;
    private double settleTime;
    private double lastCost = Double.NaN;

    // LOCK
    private LockAutoTuner lockTuner;

    public FollowerAutoTuner(Follower follower, Settings settings) {
        this.follower = follower;
        this.constants = follower.getConstants();
        this.drivetrain = follower.getDrivetrain();
        this.settings = settings == null ? new Settings() : settings;
    }

    // ------------------------------------------------------------------ control

    /** Starts from where the robot stands now: every move comes back here. */
    public void start(double now) {
        plan.clear();
        if (settings.tuneFriction) {
            plan.add(Stage.FRICTION);
        }
        if (settings.tuneHeading) {
            plan.add(Stage.HEADING);
        }
        if (settings.tuneTranslational) {
            plan.add(Stage.TRANSLATIONAL);
        }
        if (settings.tuneDrive) {
            plan.add(Stage.DRIVE);
        }
        if (settings.tuneLock) {
            plan.add(Stage.LOCK);
        }
        results.clear();
        changes.clear();
        savedUseFine = constants.useFinePIDF;
        constants.useFinePIDF = false;
        follower.update();
        origin = follower.getPose();
        startTime = now;
        planIndex = -1;
        nextStage(now);
    }

    /** One step: runs the follower (do not call follower.update() yourself) and the tests. Call every loop. */
    public Stage update(double now) {
        if (!isRunning()) {
            return stage;
        }
        if (stage == Stage.LOCK) {
            updateLock(now);
            return stage;
        }
        follower.update();
        if (follower.isPoseLost()) {
            return fail("odometry lost: check the Pinpoint cable, then run again");
        }
        if (now - startTime > settings.maxMinutes * 60) {
            keepBestOfStage("time limit");
            finishAll("time limit reached: kept the best values found so far");
            return stage;
        }
        if (stage == Stage.FRICTION) {
            updateFriction(now);
        } else {
            updatePid(now);
        }
        return stage;
    }

    /** The driver stopped it: motors off, the best gains found so far stay. */
    public void cancel() {
        if (!isRunning()) {
            return;
        }
        if (stage == Stage.LOCK && lockTuner != null) {
            lockTuner.cancel();
        }
        keepBestOfStage("stopped");
        follower.breakFollowing();
        constants.useFinePIDF = savedUseFine;
        stage = Stage.FAILED;
        message = "stopped: kept the best values found so far";
    }

    public boolean isRunning() {
        return stage != Stage.IDLE && stage != Stage.DONE && stage != Stage.FAILED;
    }

    // ------------------------------------------------------------------ stages

    private void nextStage(double now) {
        planIndex++;
        if (planIndex >= plan.size()) {
            finishAll("done");
            return;
        }
        stage = plan.get(planIndex);
        switch (stage) {
            case FRICTION:
                follower.breakFollowing();
                frictionDrive = Double.NaN;
                frictionTurn = Double.NaN;
                beginFrictionAxis(now, false);
                break;
            case HEADING:
                beginPid(now, constants.heading, "heading", new double[] {0.1, 0.002}, new double[] {10, 0.4}, 0.05);
                break;
            case TRANSLATIONAL:
                beginPid(now, constants.translational, "translational", new double[] {0.01, 0.002}, new double[] {1.0, 0.4}, 0.06);
                break;
            case DRIVE:
                beginPid(now, constants.drive, "drive", new double[] {0.002, 0.002}, new double[] {0.3, 0.3}, 0.01);
                break;
            case LOCK:
                follower.breakFollowing();
                lockTuner = new LockAutoTuner(follower.getLocalizer(), drivetrain);
                lockTuner.start(now);
                message = "lock: rocking forward and back (relay)";
                break;
            default:
                break;
        }
    }

    private void finishAll(String reason) {
        follower.breakFollowing();
        constants.useFinePIDF = savedUseFine;
        stage = Stage.DONE;
        int improved = 0;
        for (StageResult result : results) {
            if (result.ok) {
                improved++;
            }
        }
        message = reason + ": " + improved + " of " + results.size() + " stages tuned";
    }

    private Stage fail(String reason) {
        keepBestOfStage(reason);
        follower.breakFollowing();
        constants.useFinePIDF = savedUseFine;
        stage = Stage.FAILED;
        message = reason;
        return stage;
    }

    /** A PID stage that is stopped early keeps the best gains it has measured. */
    private void keepBestOfStage(String note) {
        if ((stage == Stage.HEADING || stage == Stage.TRANSLATIONAL || stage == Stage.DRIVE) && search != null && gains != null) {
            apply(search.best());
            recordPid(note);
            search = null;
        }
    }

    // ------------------------------------------------------------------ FRICTION

    private void beginFrictionAxis(double now, boolean turning) {
        frictionTurning = turning;
        frictionLow = 0;
        frictionHigh = Double.NaN;
        frictionPower = FRICTION_FIRST_POWER;
        beginPush(now);
    }

    private void beginPush(double now) {
        frictionPhase = 0;
        phaseStart = now;
        pushStart = follower.getPose();
        message = String.format(Locale.US, "F: %s push at %.3f power", frictionTurning ? "turning" : "forward", frictionPower);
    }

    /** Push out, rest, push back (only if it moved), rest; then the next power or the next axis. */
    private void updateFriction(double now) {
        double t = now - phaseStart;
        switch (frictionPhase) {
            case 0:
                if (t < settings.frictionPushSeconds) {
                    push(frictionPower);
                    return;
                }
                drivetrain.stop();
                Pose pose = follower.getPose();
                frictionMoved = frictionTurning
                        ? Math.abs(MathUtil.angleDifference(pose.heading, pushStart.heading)) > FRICTION_TURN
                        : pose.distanceTo(pushStart) > FRICTION_MOVE;
                frictionPhase = 1;
                phaseStart = now;
                return;
            case 1:
                drivetrain.stop();
                if (t < FRICTION_REST) {
                    return;
                }
                frictionPhase = frictionMoved ? 2 : 3;
                phaseStart = now;
                return;
            case 2:
                // The same push the other way brings the robot back to about where it was.
                if (t < settings.frictionPushSeconds) {
                    push(-frictionPower);
                    return;
                }
                drivetrain.stop();
                frictionPhase = 3;
                phaseStart = now;
                return;
            default:
                drivetrain.stop();
                if (t < FRICTION_REST) {
                    return;
                }
                nextPush(now);
                return;
        }
    }

    private void push(double power) {
        if (frictionTurning) {
            drivetrain.runFollower(Vector2d.ZERO, Vector2d.ZERO, power, 1);
        } else {
            drivetrain.runFollower(new Vector2d(power, 0), Vector2d.ZERO, 0, 1);
        }
    }

    private void nextPush(double now) {
        if (frictionMoved) {
            frictionHigh = frictionPower;
        } else {
            frictionLow = frictionPower;
        }
        boolean gaveUp = Double.isNaN(frictionHigh) && frictionPower >= FRICTION_MAX_POWER;
        boolean found = !Double.isNaN(frictionHigh) && frictionHigh - frictionLow < FRICTION_RESOLUTION;
        if (gaveUp || found) {
            double result = found ? frictionHigh : Double.NaN;
            if (frictionTurning) {
                frictionTurn = result;
                endFriction(now);
            } else {
                frictionDrive = result;
                beginFrictionAxis(now, true);
            }
            return;
        }
        frictionPower = Double.isNaN(frictionHigh) ? FRICTION_MAX_POWER : 0.5 * (frictionLow + frictionHigh);
        beginPush(now);
    }

    private void endFriction(double now) {
        String before = String.format(Locale.US, "drive F %.3f, turn F %.3f", constants.translational.f, constants.heading.f);
        StringBuilder note = new StringBuilder();
        if (!Double.isNaN(frictionDrive)) {
            double f = MathUtil.clamp(FRICTION_SHARE * frictionDrive, 0, MAX_F);
            setF(f, "translational", constants.translational);
            setF(f, "drive", constants.drive);
            setF(f, "translationalFine", constants.translationalFine);
            setF(f, "driveFine", constants.driveFine);
            setF(f, "lockTranslational", constants.lockTranslational);
            note.append(String.format(Locale.US, "moved at %.3f power", frictionDrive));
        } else {
            note.append("did not move forward by ").append(FRICTION_MAX_POWER).append(" power");
        }
        if (!Double.isNaN(frictionTurn)) {
            double f = MathUtil.clamp(FRICTION_SHARE * frictionTurn, 0, MAX_F);
            setF(f, "heading", constants.heading);
            setF(f, "headingFine", constants.headingFine);
            setF(f, "lockHeading", constants.lockHeading);
            note.append(String.format(Locale.US, ", turned at %.3f power", frictionTurn));
        } else {
            note.append(", did not turn by ").append(FRICTION_MAX_POWER).append(" power");
        }
        String after = String.format(Locale.US, "drive F %.3f, turn F %.3f", constants.translational.f, constants.heading.f);
        boolean ok = !Double.isNaN(frictionDrive) && !Double.isNaN(frictionTurn);
        results.add(new StageResult(Stage.FRICTION, ok, Double.NaN, Double.NaN, 0, before, after, note.toString()));
        nextStage(now);
    }

    private void setF(double f, String name, PIDFCoefficients target) {
        target.f = round(f, 4);
        changes.put(name + "/f", target.f);
    }

    // ------------------------------------------------------------------ HEADING, TRANSLATIONAL, DRIVE

    private void beginPid(double now, PIDFCoefficients target, String name, double[] min, double[] max, double defaultRatio) {
        gains = target;
        gainsName = name;
        gainsBefore = describe(target);
        double p = target.p > 0 ? target.p : Math.sqrt(min[0] * max[0]);
        double ratio = target.p > 0 && target.d > 0 ? target.d / target.p : defaultRatio;
        // One run never moves P more than ten times up or down: a big change should be looked at.
        double[] low = {Math.max(min[0], p / MAX_CHANGE), min[1]};
        double[] high = {Math.min(max[0], p * MAX_CHANGE), max[1]};
        search = new PatternSearch(new double[] {p, ratio}, low, high, 1.6, 1.08, settings.minImprovement);
        tries = 0;
        runaways = 0;
        startEvaluation(now);
    }

    /** Next gains to try (or the end of the stage), then back to the start if needed, then the first move. */
    private void startEvaluation(double now) {
        trying = tries >= settings.maxTries || runaways > MAX_RUNAWAYS ? null : search.next();
        if (trying == null) {
            endPid(now);
            return;
        }
        trial = 0;
        costSum = 0;
        Pose pose = follower.getPose();
        boolean away = pose.distanceTo(origin) > 2.5
                || Math.abs(MathUtil.angleDifference(origin.heading, pose.heading)) > Math.toRadians(5);
        if (away) {
            // Drive back with the best gains so far, then switch to the ones being tried.
            apply(search.best());
            follower.holdPoint(origin);
            recentering = true;
            recenterStart = now;
            message = gainsName + ": back to the start";
        } else {
            apply(trying);
            beginTrial(now);
        }
    }

    private void updatePid(double now) {
        if (recentering) {
            Pose pose = follower.getPose();
            Pose velocity = follower.getVelocity();
            boolean there = pose.distanceTo(origin) < 1.0
                    && Math.abs(MathUtil.angleDifference(origin.heading, pose.heading)) < Math.toRadians(2)
                    && Math.hypot(velocity.x, velocity.y) < 2;
            if (there || now - recenterStart > RECENTER_TIMEOUT) {
                recentering = false;
                apply(trying);
                beginTrial(now);
            }
            return;
        }
        sample(now);
        if (runaway) {
            // Ran away: stop it now, back to the best gains, and count this try as very bad.
            runaways++;
            apply(search.best());
            follower.holdPoint(follower.getPose());
            lastCost = RUNAWAY_COST;
            search.report(RUNAWAY_COST);
            tries++;
            message = gainsName + ": that try ran away, back to the best";
            startEvaluation(now);
            return;
        }
        if (!trialDone(now)) {
            return;
        }
        costSum += trialCost();
        if (trial == 0) {
            trial = 1;
            beginTrial(now);
            return;
        }
        lastCost = costSum / 2;
        search.report(lastCost);
        tries++;
        message = String.format(Locale.US, "%s: try %d/%d cost %.3f (best %.3f, start %.3f)", gainsName, tries,
                settings.maxTries, lastCost, search.bestCost(), search.startCost());
        startEvaluation(now);
    }

    /** Starts one move: out on trial 0, back to the start on trial 1. */
    private void beginTrial(double now) {
        trialStart = now;
        lastSampleTime = now;
        itae = 0;
        overshoot = 0;
        lastError = 0;
        finished = false;
        finishTime = 0;
        finishError = 0;
        runaway = false;
        settleSpeed = 0;
        settleTime = 0;
        Pose pose = follower.getPose();
        switch (stage) {
            case HEADING: {
                trialHeading = trial == 0 ? MathUtil.normalizeAngle(origin.heading + settings.turnStep) : origin.heading;
                stepSize = Math.max(Math.toRadians(5), Math.abs(settings.turnStep));
                double error = MathUtil.angleDifference(trialHeading, pose.heading);
                startSign = error >= 0 ? 1 : -1;
                follower.turnTo(trialHeading);
                break;
            }
            case TRANSLATIONAL: {
                Vector2d side = new Vector2d(-Math.sin(origin.heading), Math.cos(origin.heading));
                trialTarget = trial == 0 ? origin.plus(side.times(settings.sideStep)) : origin;
                stepSize = Math.max(1, settings.sideStep);
                trialDirection = directionTo(pose, trialTarget, side.times(trial == 0 ? 1 : -1));
                follower.holdPoint(trialTarget);
                break;
            }
            default: {
                Vector2d forward = new Vector2d(Math.cos(origin.heading), Math.sin(origin.heading));
                trialTarget = trial == 0 ? origin.plus(forward.times(settings.driveDistance)) : origin;
                stepSize = Math.max(1, settings.driveDistance);
                trialDirection = directionTo(pose, trialTarget, forward.times(trial == 0 ? 1 : -1));
                follower.followPath(follower.pathTo(trialTarget), true);
                break;
            }
        }
        message = String.format(Locale.US, "%s: try %d/%d, move %s", gainsName, tries + 1, settings.maxTries,
                trial == 0 ? "out" : "back");
    }

    private static Vector2d directionTo(Pose from, Pose to, Vector2d fallback) {
        Vector2d offset = to.position().minus(from.position());
        return offset.norm() > 0.5 ? offset.times(1 / offset.norm()) : fallback.normalized();
    }

    /** Adds this loop to the measurements of the move. */
    private void sample(double now) {
        double t = now - trialStart;
        double dt = MathUtil.clamp(now - lastSampleTime, 0, 0.1);
        lastSampleTime = now;
        Pose pose = follower.getPose();
        double error;
        double past;
        if (stage == Stage.HEADING) {
            double signed = MathUtil.angleDifference(trialHeading, pose.heading);
            error = Math.abs(signed);
            past = -startSign * signed;
        } else {
            Vector2d toTarget = trialTarget.position().minus(pose.position());
            error = toTarget.norm();
            past = -toTarget.dot(trialDirection);
        }
        itae += t * error / stepSize * dt;
        overshoot = Math.max(overshoot, past);
        lastError = error;
        if (stage == Stage.DRIVE && !finished && !follower.isBusy()) {
            finished = true;
            finishTime = t;
            finishError = error;
        }
        // Still moving once it should have settled (jitter, ringing): measured, and it costs.
        boolean settling = stage == Stage.DRIVE ? finished
                : t > 0.6 * (stage == Stage.HEADING ? settings.turnSeconds : settings.stepSeconds);
        if (settling) {
            Pose velocity = follower.getVelocity();
            double speed = stage == Stage.HEADING ? Math.abs(velocity.heading) : Math.hypot(velocity.x, velocity.y);
            settleSpeed += speed * dt;
            settleTime += dt;
        }
        double limit = stage == Stage.DRIVE ? Math.max(settings.maxTravel, settings.driveDistance + 12) : settings.maxTravel;
        boolean tooFar = pose.distanceTo(origin) > limit;
        boolean spinning = stage == Stage.HEADING && error > 1.6 * stepSize + Math.toRadians(10);
        boolean pushedAway = stage == Stage.TRANSLATIONAL && error > stepSize + 12;
        runaway = tooFar || spinning || pushedAway;
    }

    private boolean trialDone(double now) {
        double t = now - trialStart;
        switch (stage) {
            case HEADING:
                return t >= settings.turnSeconds;
            case TRANSLATIONAL:
                return t >= settings.stepSeconds;
            default:
                return (finished && t - finishTime >= DRIVE_HOLD_AFTER_FINISH) || t >= driveTimeLimit();
        }
    }

    /** Longest a straight run may take before it counts as not finished (seconds). */
    private double driveTimeLimit() {
        return 1.5 + 4 * settings.driveDistance / Math.max(10, constants.maxVelocity) + 1.0;
    }

    /**
     * Cost of one move (lower is better). Turns and side steps: the time-weighted error (ITAE,
     * error as a share of the step), plus overshoot, the error left at the end and any movement
     * left once it should have settled (jitter). Straight runs: seconds to finish, plus a quarter
     * second for every inch of overshoot and of end error, plus the jitter after the finish.
     */
    private double trialCost() {
        double jitter = settleTime > 0 ? settleSpeed / settleTime : 0;
        if (stage == Stage.DRIVE) {
            double time = finished ? finishTime : driveTimeLimit() + 2;
            double error = finished ? finishError : lastError;
            return time + 0.25 * Math.max(0, overshoot) + 0.25 * error + 0.1 * jitter + (follower.wasStuck() ? 2 : 0);
        }
        return itae + 0.15 * Math.max(0, overshoot) / stepSize + 0.5 * lastError / stepSize + 0.2 * jitter / stepSize;
    }

    private void endPid(double now) {
        if (search != null) {
            apply(search.best());
            recordPid("");
            search = null;
        }
        follower.holdPoint(origin);
        nextStage(now);
    }

    private void recordPid(String note) {
        String after = describe(gains);
        boolean ok = search.evaluations() > 0 && !(search.bestCost() >= RUNAWAY_COST);
        results.add(new StageResult(stage, ok, search.startCost(), search.bestCost(), tries, gainsBefore, after, note));
        changes.put(gainsName + "/p", gains.p);
        changes.put(gainsName + "/d", gains.d);
    }

    /** values = {P, D/P}. */
    private void apply(double[] values) {
        gains.p = round(values[0], 4);
        gains.d = round(values[0] * values[1], 5);
    }

    private static String describe(PIDFCoefficients coefficients) {
        return String.format(Locale.US, "P %.4f D %.5f F %.3f", coefficients.p, coefficients.d, coefficients.f);
    }

    // ------------------------------------------------------------------ LOCK

    private void updateLock(double now) {
        LockAutoTuner.Phase phase = lockTuner.update(now);
        if (phase != LockAutoTuner.Phase.DONE && phase != LockAutoTuner.Phase.FAILED) {
            message = "lock: " + lockTuner.getMessage();
            return;
        }
        String before = "translational " + describe(constants.lockTranslational) + ", heading " + describe(constants.lockHeading);
        if (phase == LockAutoTuner.Phase.DONE) {
            double[] translational = lockTuner.translationalGains();
            double[] heading = lockTuner.headingGains();
            constants.lockTranslational.p = round(translational[0], 4);
            constants.lockTranslational.i = round(translational[1], 4);
            constants.lockTranslational.d = round(translational[2], 5);
            constants.lockHeading.p = round(heading[0], 4);
            constants.lockHeading.i = round(heading[1], 4);
            constants.lockHeading.d = round(heading[2], 5);
            for (String part : new String[] {"p", "i", "d"}) {
                changes.put("lockTranslational/" + part, value(constants.lockTranslational, part));
                changes.put("lockHeading/" + part, value(constants.lockHeading, part));
            }
        }
        String after = "translational " + describe(constants.lockTranslational) + ", heading " + describe(constants.lockHeading);
        results.add(new StageResult(Stage.LOCK, phase == LockAutoTuner.Phase.DONE, Double.NaN, Double.NaN, 0,
                before, after, lockTuner.getMessage()));
        // The follower missed the loops of the relay test: start it again from where the robot is.
        follower.update();
        nextStage(now);
    }

    private static double value(PIDFCoefficients coefficients, String part) {
        switch (part) {
            case "p":
                return coefficients.p;
            case "i":
                return coefficients.i;
            case "d":
                return coefficients.d;
            default:
                return coefficients.f;
        }
    }

    private static double round(double value, int decimals) {
        double scale = Math.pow(10, decimals);
        return Math.round(value * scale) / scale;
    }

    // ------------------------------------------------------------------ results

    public Stage getStage() {
        return stage;
    }

    /** What it is doing now, or how it ended. */
    public String getMessage() {
        return message;
    }

    /** Tries done in the current stage. */
    public int getTries() {
        return tries;
    }

    /** Stage number now (1 is the first) and how many there are. */
    public int getStageNumber() {
        return Math.max(0, Math.min(planIndex + 1, plan.size()));
    }

    public int getStageCount() {
        return plan.size();
    }

    /** Cost of the last try in the current stage (NaN before the first). */
    public double getLastCost() {
        return lastCost;
    }

    /** Best cost so far in the current stage (NaN outside HEADING, TRANSLATIONAL and DRIVE). */
    public double getBestCost() {
        return search == null ? Double.NaN : search.bestCost();
    }

    /** Cost of the gains the stage started with. */
    public double getStartCost() {
        return search == null ? Double.NaN : search.startCost();
    }

    /** One line per finished stage. */
    public List<StageResult> getResults() {
        return Collections.unmodifiableList(results);
    }

    /**
     * Every value changed, by its place in FollowerConstants: "heading/p", "translational/f",
     * "lockHeading/i"... (the Tuning id is the follower's group plus this, for example
     * "Follower/heading/p").
     */
    public Map<String, Double> getChanges() {
        return Collections.unmodifiableMap(changes);
    }

    public Settings getSettings() {
        return settings;
    }

    /** Where every move starts and ends. */
    public Pose getOrigin() {
        return origin;
    }

    public String summary() {
        StringBuilder builder = new StringBuilder(message);
        for (StageResult result : results) {
            builder.append('\n').append(result);
        }
        return builder.toString();
    }
}
