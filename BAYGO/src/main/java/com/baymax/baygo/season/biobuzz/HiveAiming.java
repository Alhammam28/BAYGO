package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.shooting.ShotSolution;
import com.baymax.baygo.shooting.ShotSolver;

/**
 * Aiming at the HIVE every loop: picks the CELL (by field half by default), solves the shot, and
 * says whether shooting now can score and what to do if not.
 */
public class HiveAiming {
    private final Hive hive;
    private final TargetSelector selector;
    private final ShotSolver solver;
    /** Shooting window. */
    public double minDistance = 20;
    public double maxDistance = 80;
    public double maxOffAxis = Math.toRadians(35);
    /**
     * Use the HIVE state (which CELL is up) for "ready" and advice. Keep it true and press X (or call
     * Hive.tipped()) on every TIP; set false to aim and shoot purely by field half.
     */
    public boolean trackHiveState = true;

    private Hive.Cell targetCell;
    private ShotSolution shot;

    public HiveAiming(Hive hive, TargetSelector selector, ShotSolver solver) {
        this.hive = hive;
        this.selector = selector;
        this.solver = solver;
        update(Pose.ZERO, Pose.ZERO);
    }

    /** Re-aims for the robot's current pose and field velocity. */
    public void update(Pose robot, Pose fieldVelocity) {
        targetCell = selector.select(robot.position(), hive);
        shot = solver.solve(robot, fieldVelocity, hive.target(targetCell));
    }

    /** CELL being aimed at right now. */
    public Hive.Cell getTargetCell() {
        return targetCell;
    }

    public ShotSolution getShot() {
        return shot;
    }

    public boolean isTargetUp() {
        return hive.isUp(targetCell);
    }

    public boolean isInFront() {
        return hive.isInFront(shot.shooterPosition, maxOffAxis, targetCell);
    }

    public boolean isInRange() {
        return shot.distance >= minDistance && shot.distance <= maxDistance;
    }

    /** True when a shot from here can score: right CELL is up, robot in front of it, distance OK. */
    public boolean isReady() {
        return (!trackHiveState || isTargetUp()) && isInFront() && isInRange();
    }

    /** CELL worth scoring in now: the upward CELL when the state is tracked, otherwise the one on this half. */
    public Hive.Cell scoringCell() {
        return trackHiveState ? hive.getUpCell() : targetCell;
    }

    /** What the drivers should do to be able to score. */
    public String advice() {
        if (trackHiveState && !isTargetUp()) {
            return "this CELL is DOWN - collect here, or go to the " + Hive.halfName(hive.getUpCell());
        }
        if (!isInFront()) {
            return "move in front of the " + targetCell + " CELL";
        }
        if (shot.distance < minDistance) {
            return "too close, back up";
        }
        if (shot.distance > maxDistance) {
            return "too far, get closer";
        }
        return "READY";
    }

    public Hive getHive() {
        return hive;
    }

    public TargetSelector getSelector() {
        return selector;
    }
}
