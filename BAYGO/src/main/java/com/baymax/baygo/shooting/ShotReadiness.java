package com.baymax.baygo.shooting;

import com.baymax.baygo.dashboard.Tune;

/**
 * Is it a good moment to shoot? Flywheel at speed, turret on target, robot slow enough, in range
 * and the CELL up, all held for a short moment. Tells the driver why not when it is not.
 */
public class ShotReadiness {
    @Tune(min = 10, max = 500, step = 5, help = "Flywheel speed error allowed, rpm")
    public double flywheelTolerance = 75;
    @Tune(min = 0.2, max = 10, step = 0.1, degrees = true, help = "Turret aim error allowed")
    public double turretTolerance = Math.toRadians(1.5);
    @Tune(min = 0, max = 60, step = 1, help = "Fastest the robot may move while shooting, in/s")
    public double maxRobotSpeed = 8;
    @Tune(min = 0, max = 1, step = 0.05, help = "Everything must stay ready this long first, s")
    public double stableSeconds = 0.12;
    @Tune(help = "Auto-fire: feed by itself as soon as everything is ready")
    public boolean autoFire = false;

    /** The answer for one loop. */
    public static final class Status {
        public boolean ready;
        /** True only on the loop it became ready (for a rumble). */
        public boolean becameReady;
        /** What is missing, or "READY". */
        public String reason = "";
    }

    private double allGoodSince = Double.NaN;
    private boolean wasReady;
    private final Status status = new Status();

    public Status update(double time, double flywheelError, double turretError, double robotSpeed,
                         boolean inRange, boolean cellUp) {
        String missing = null;
        if (!cellUp) {
            missing = "CELL is down";
        } else if (!inRange) {
            missing = "out of range";
        } else if (Math.abs(flywheelError) > flywheelTolerance) {
            missing = "flywheel " + Math.round(-flywheelError) + " rpm";
        } else if (Math.abs(turretError) > turretTolerance) {
            missing = "turret aiming";
        } else if (robotSpeed > maxRobotSpeed) {
            missing = "moving too fast";
        }
        if (missing != null) {
            allGoodSince = Double.NaN;
        } else if (Double.isNaN(allGoodSince)) {
            allGoodSince = time;
        }
        boolean ready = missing == null && time - allGoodSince >= stableSeconds - 1e-9;
        status.becameReady = ready && !wasReady;
        status.ready = ready;
        status.reason = ready ? "READY" : missing != null ? missing : "settling";
        wasReady = ready;
        return status;
    }

    public Status last() {
        return status;
    }

    /** Not trying to shoot (for example the flywheel is off): not ready, with this reason. */
    public Status idle(String reason) {
        allGoodSince = Double.NaN;
        wasReady = false;
        status.ready = false;
        status.becameReady = false;
        status.reason = reason;
        return status;
    }

    /** Forgets the last loops (call when an OpMode starts). */
    public void reset() {
        idle("");
    }
}
