package com.baymax.baygo.sim;

import com.baymax.baygo.geometry.Pose;

import java.util.Locale;

/**
 * Timed driver drills for the Practice tab. Every drill has fixed conditions (the time, the balls
 * at the start, the defense robot on or off), so results from different drivers and days can share
 * one leaderboard on the laptop.
 */
public final class PracticeChallenge {
    /** The drills. FREE is the normal 2:00 TeleOp without a score. */
    public enum Kind {
        FREE("Free practice", "A full 2:00 TeleOp, nothing timed", 120, "", false, false, 3),
        SCORE_3("Score 3", "Score the 3 balls you start with, as fast as you can (LB flywheel, RT shoot)",
                60, "s", true, false, 3),
        LOAD_AND_SCORE("Load and score 3", "Start empty: load 3 at a FLOWER or your LOADING ZONE (LT), then score them",
                90, "s", true, false, 0),
        PARK("Park", "Get to your PARK spot (where the B button goes) and stop within 2 in of it",
                30, "s", true, false, 3),
        SPRINT("Most in 60 s", "Score as many balls as you can in 60 seconds", 60, "balls", false, false, 3),
        HOLD("Hold the spot", "A defense robot pushes for 30 s: stay within 3 in of the shooting spot as long as you can",
                30, "s", false, true, 3);

        public final String label;
        public final String help;
        /** Time limit (s). */
        public final double seconds;
        /** "s" or "balls" ("" for FREE). */
        public final String unit;
        /** Faster wins (true) or more wins (false). */
        public final boolean lowerIsBetter;
        /** A defense robot comes and pushes. */
        public final boolean defense;
        /** Balls in the robot at the start. */
        public final int startBalls;

        Kind(String label, String help, double seconds, String unit, boolean lowerIsBetter, boolean defense,
             int startBalls) {
            this.label = label;
            this.help = help;
            this.seconds = seconds;
            this.unit = unit;
            this.lowerIsBetter = lowerIsBetter;
            this.defense = defense;
            this.startBalls = startBalls;
        }

        /** The kind with this name, or FREE. */
        public static Kind parse(String name) {
            if (name != null) {
                for (Kind kind : values()) {
                    if (kind.name().equalsIgnoreCase(name.trim())) {
                        return kind;
                    }
                }
            }
            return FREE;
        }

        /** "7.4 s" or "5 balls". */
        public String format(double result) {
            if (Double.isNaN(result)) {
                return "-";
            }
            return "s".equals(unit) ? String.format(Locale.US, "%.1f s", result)
                    : String.format(Locale.US, "%d %s", Math.round(result), unit);
        }
    }

    /** Balls to score in SCORE_3 and LOAD_AND_SCORE. */
    public static final int BALLS = 3;
    /** PARK: this close to the spot (in)... */
    public static final double PARK_DISTANCE = 2;
    /** ...and slower than this (in/s). */
    public static final double STOPPED_SPEED = 2;
    /** HOLD: within this of the shooting spot (in). */
    public static final double HOLD_DISTANCE = 3;

    private final Kind kind;
    private boolean done;
    private double result = Double.NaN;
    private double held;
    private String progress = "";

    public PracticeChallenge(Kind kind) {
        this.kind = kind == null ? Kind.FREE : kind;
        progress = describeStart();
    }

    private String describeStart() {
        switch (kind) {
            case SCORE_3:
            case LOAD_AND_SCORE:
                return "0/" + BALLS;
            case SPRINT:
                return "0 balls";
            case HOLD:
                return "0.0 s";
            default:
                return "";
        }
    }

    /**
     * One simulation step, after the physics.
     *
     * @param time     seconds since the start
     * @param dt       step length (s)
     * @param scored   balls scored so far
     * @param pose     the robot now
     * @param speed    robot speed (in/s)
     * @param park     the PARK spot
     * @param shooting the shooting spot
     */
    public void update(double time, double dt, int scored, Pose pose, double speed, Pose park, Pose shooting) {
        if (done) {
            return;
        }
        boolean timeUp = time >= kind.seconds - 1e-9;
        switch (kind) {
            case SCORE_3:
            case LOAD_AND_SCORE:
                progress = Math.min(scored, BALLS) + "/" + BALLS;
                if (scored >= BALLS) {
                    finish(time);
                }
                break;
            case PARK: {
                double distance = pose.distanceTo(park);
                progress = distance <= PARK_DISTANCE ? "stop!" : String.format(Locale.US, "%.0f in", distance);
                if (distance <= PARK_DISTANCE && speed < STOPPED_SPEED) {
                    finish(time);
                }
                break;
            }
            case SPRINT:
                progress = scored + (scored == 1 ? " ball" : " balls");
                if (timeUp) {
                    finish(scored);
                }
                break;
            case HOLD:
                if (pose.distanceTo(shooting) <= HOLD_DISTANCE) {
                    held += dt;
                }
                progress = String.format(Locale.US, "%.1f s", held);
                if (timeUp) {
                    finish(held);
                }
                break;
            default:
                break;
        }
        if (timeUp && !done) {
            done = true;   // FREE ends here; a timed drill that was not finished has no result
            if (kind != Kind.FREE) {
                progress = "time up";
            }
        }
    }

    private void finish(double value) {
        done = true;
        result = value;
        progress = kind.format(value);
    }

    public Kind getKind() {
        return kind;
    }

    public boolean isDone() {
        return done;
    }

    /** Seconds or balls; NaN for FREE and for a drill the time ran out on. */
    public double getResult() {
        return result;
    }

    /** Short, for the page's tile: "2/3", "14 in", "12.4 s", then the result ("7.4 s") or "time up". */
    public String getProgress() {
        return progress;
    }

    /** "Score 3: 7.4 s" or "Score 3: time ran out". */
    public String summary() {
        if (kind == Kind.FREE) {
            return "Time!";
        }
        return kind.label + ": " + (Double.isNaN(result) ? "time ran out" : kind.format(result));
    }
}
