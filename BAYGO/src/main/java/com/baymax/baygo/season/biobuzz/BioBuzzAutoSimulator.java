package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Routine;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Step;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.util.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * Runs the real BIOBUZZ Auto steps ({@link BioBuzzAutoPlan}) on the real BAYGO follower with a
 * simulated robot: where each robot is at every moment, how long each step takes, which volleys
 * can TIP the HIVE, and what goes wrong (collisions, crossing, shooting at a DOWN CELL, no PARK).
 */
public final class BioBuzzAutoSimulator {
    public static final double AUTO_SECONDS = 30;
    private static final double DT = 0.01;
    private static final double SAMPLE_PERIOD = 0.05;
    private static final int PATH_SAMPLES = 24;

    /** One step on the timeline. */
    public static final class TimedStep {
        public final String label;
        public final Step.Kind kind;
        public final double start;
        public final double end;
        /** Sampled path (x, y, x, y, ...) for drives, empty otherwise. */
        public final double[] points;

        TimedStep(String label, Step.Kind kind, double start, double end, double[] points) {
            this.label = label;
            this.kind = kind;
            this.start = start;
            this.end = end;
            this.points = points;
        }
    }

    /** One volley: when, from where, and at which CELL (the one facing that half). */
    public static final class Volley {
        public final int robot;
        public final String label;
        public final double start;
        public final double end;
        public final Hive.Cell cell;
        /** False when that CELL is DOWN at the time: the balls cannot score and nothing TIPs. */
        public boolean valid;

        Volley(int robot, String label, double start, double end, Hive.Cell cell) {
            this.robot = robot;
            this.label = label;
            this.start = start;
            this.end = end;
            this.cell = cell;
        }
    }

    /** The two robots overlap from start to end (seconds), first touching near x, y. */
    public static final class Contact {
        public final double start;
        public double end;
        public final double x;
        public final double y;

        Contact(double start, double x, double y) {
            this.start = start;
            this.end = start;
            this.x = x;
            this.y = y;
        }
    }

    /** Everything one robot did in the simulated AUTO. */
    public static final class RobotRun {
        public final Routine routine;
        public final StartPosition start;
        public final List<double[]> samples = new ArrayList<>();
        public final List<TimedStep> steps = new ArrayList<>();
        public final List<Volley> volleys = new ArrayList<>();
        public final List<String> notes = new ArrayList<>();
        public double finishTime = Double.NaN;
        public double leaveTime = Double.NaN;
        public double crossTime = Double.NaN;
        public boolean parked;
        public boolean parkSafetyUsed;
        public double drivingSeconds;

        RobotRun(Routine routine, StartPosition start) {
            this.routine = routine;
            this.start = start;
        }
    }

    /** A whole alliance: our robot, maybe a partner, the HIVE over time, points and warnings. */
    public static final class Plan {
        public final Alliance alliance;
        public final List<RobotRun> robots = new ArrayList<>();
        public final List<Volley> volleys = new ArrayList<>();
        public final List<Double> tips = new ArrayList<>();
        public final List<String> warnings = new ArrayList<>();
        /** Every time the two robots touch (real square footprints, real headings). */
        public final List<Contact> contacts = new ArrayList<>();
        public int leavePoints;
        public int parkPoints;
        public int tipPoints;

        Plan(Alliance alliance) {
            this.alliance = alliance;
        }

        public int totalPoints() {
            return leavePoints + parkPoints + tipPoints;
        }
    }

    /** What the simulation needs from the robot settings. */
    public static final class Settings {
        public FollowerConstants follower = new FollowerConstants();
        public double shotDistance = 36;
        public double shotSideways = 9;
        public AutoTiming timing = new AutoTiming();
        public double strafeMultiplier = 1.25;
    }

    private BioBuzzAutoSimulator() {
    }

    /** Simulates our routine and (unless partnerRoutine is null) the partner's, then checks them together. */
    public static Plan plan(Alliance alliance, Routine routine, StartPosition start,
                            Routine partnerRoutine, StartPosition partnerStart, Settings settings) {
        Plan plan = new Plan(alliance);
        plan.robots.add(run(alliance, routine, start, settings, 0));
        if (partnerRoutine != null) {
            plan.robots.add(run(alliance, partnerRoutine, partnerStart, settings, 1));
        }
        check(plan, settings);
        return plan;
    }

    /** One robot through its whole routine, with the park safety of the real auto. */
    public static RobotRun run(Alliance alliance, Routine routine, StartPosition start, Settings settings, int robotIndex) {
        BioBuzzPaths paths = new BioBuzzPaths(alliance, settings.shotDistance, settings.shotSideways);
        AutoTiming timing = settings.timing;
        List<Step> steps = BioBuzzAutoPlan.steps(routine, paths, start, timing);
        SimulatedMecanum robot = new SimulatedMecanum();
        com.baymax.baygo.sim.SimModel.DEFAULT.applyTo(robot, settings.follower);
        robot.strafeMultiplier = settings.strafeMultiplier;
        Follower follower = new Follower(robot, robot, settings.follower, robot.clock);
        follower.setStartingPose(paths.start(start));

        RobotRun run = new RobotRun(routine, start);
        Pose parkPose = BioBuzzAutoPlan.parkPose(routine, paths);
        double shootSeconds = Math.min(timing.readyTimeout, timing.plannerReadySeconds) + timing.feedSeconds;
        double parkSafetyTime = AUTO_SECONDS - timing.parkReserve;
        int index = 0;
        boolean stepStarted = false;
        double stepStart = 0;
        boolean done = false;
        boolean parkingSafety = false;
        double parkSafetyStart = 0;
        double[] parkSafetyPoints = new double[0];
        double nextSample = 0;

        while (robot.clock.seconds() <= AUTO_SECONDS + 1e-9) {
            double now = robot.clock.seconds();
            if (!done && !parkingSafety && now >= parkSafetyTime) {
                if (stepStarted && index < steps.size() && steps.get(index).isTimed()) {
                    Step cut = steps.get(index);
                    run.steps.add(new TimedStep(cut.label + " (cut short)", cut.kind, stepStart, now,
                            cut.path == null ? new double[0] : sample(cut.path)));
                }
                PathChain toPark = BioBuzz.safePath(follower.getPose(), parkPose, alliance);
                follower.followPath(toPark);
                parkingSafety = true;
                parkSafetyStart = now;
                parkSafetyPoints = sample(toPark);
                run.parkSafetyUsed = true;
                run.notes.add(String.format(Locale.US, "park safety took over at %.1f s", now));
            }
            if (parkingSafety && !done) {
                if (!follower.isBusy() && now > parkSafetyStart) {
                    run.steps.add(new TimedStep("PARK (park safety)", Step.Kind.DRIVE, parkSafetyStart, now, parkSafetyPoints));
                    done = true;
                    run.finishTime = now;
                }
            } else if (!done) {
                while (index < steps.size()) {
                    Step step = steps.get(index);
                    if (!stepStarted) {
                        stepStarted = true;
                        stepStart = now;
                        if (step.kind == Step.Kind.DRIVE) {
                            follower.followPath(step.path);
                        }
                    }
                    boolean finished;
                    switch (step.kind) {
                        case DRIVE:
                            finished = now > stepStart && !follower.isBusy();
                            break;
                        case SHOOT:
                            finished = now - stepStart >= shootSeconds - 1e-9;
                            break;
                        case PICKUP:
                        case WAIT:
                            finished = now - stepStart >= step.seconds - 1e-9;
                            break;
                        case WAIT_UNTIL:
                            finished = now >= step.seconds - 1e-9;
                            break;
                        default:
                            finished = true;
                            break;
                    }
                    if (!finished) {
                        break;
                    }
                    if (step.isTimed()) {
                        run.steps.add(new TimedStep(step.label, step.kind, stepStart, now,
                                step.path == null ? new double[0] : sample(step.path)));
                    }
                    if (step.kind == Step.Kind.DRIVE) {
                        run.drivingSeconds += now - stepStart;
                    }
                    if (step.kind == Step.Kind.SHOOT) {
                        Hive.Cell cell = TargetSelector.halfOf(follower.getPose().position());
                        run.volleys.add(new Volley(robotIndex, step.label, stepStart, now, cell));
                    }
                    index++;
                    stepStarted = false;
                }
                if (index >= steps.size()) {
                    done = true;
                    run.finishTime = now;
                }
            }

            Pose pose = follower.getPose();
            if (now >= nextSample - 1e-9) {
                run.samples.add(new double[] {round(now), round(pose.x), round(pose.y), Math.round(pose.heading * 1000) / 1000.0});
                nextSample += SAMPLE_PERIOD;
            }
            if (Double.isNaN(run.leaveTime) && BioBuzz.distanceToWalls(pose.position()) > BioBuzz.ROBOT_HALF_SIZE + 0.5) {
                run.leaveTime = now;
            }
            if (Double.isNaN(run.crossTime) && !BioBuzz.robotOnOwnSide(pose, alliance)) {
                run.crossTime = now;
            }
            follower.update();
            robot.step(DT);
        }
        run.parked = BioBuzz.robotInLoadingZone(follower.getPose(), alliance);
        return run;
    }

    /** HIVE over time, points, and everything worth a warning. */
    private static void check(Plan plan, Settings settings) {
        for (RobotRun run : plan.robots) {
            plan.volleys.addAll(run.volleys);
        }
        Collections.sort(plan.volleys, new Comparator<Volley>() {
            @Override
            public int compare(Volley a, Volley b) {
                return Double.compare(a.start, b.start);
            }
        });
        Hive.Cell up = Hive.startingUpCell(plan.alliance);
        List<Double> pendingTips = new ArrayList<>();
        for (Volley volley : plan.volleys) {
            Collections.sort(pendingTips);
            while (!pendingTips.isEmpty() && pendingTips.get(0) <= volley.start + 1e-9) {
                pendingTips.remove(0);
                up = up.other();
            }
            volley.valid = volley.cell == up;
            if (volley.valid) {
                if (pendingTips.isEmpty()) {
                    pendingTips.add(volley.end);
                    plan.tips.add(volley.end);
                }
                // otherwise it joins a volley that is already filling this CELL (one TIP for both)
            } else {
                plan.warnings.add(String.format(Locale.US,
                        "%s %s at %.1f s aims at the %s CELL, which is DOWN then: no TIP. %s",
                        robotName(volley.robot), volley.label, volley.start, volley.cell,
                        volley.robot == 0 && plan.robots.get(0).routine == Routine.CYCLE && plan.robots.size() == 1
                                ? "CYCLE needs a SUPPORT partner."
                                : "Wait longer (Auto timing) or shoot from the other half."));
            }
        }
        plan.tipPoints = 20 * plan.tips.size();

        String[] names = {robotName(0), robotName(1)};
        for (int i = 0; i < plan.robots.size(); i++) {
            RobotRun run = plan.robots.get(i);
            if (!Double.isNaN(run.leaveTime)) {
                plan.leavePoints += 3;
            }
            if (run.parked) {
                plan.parkPoints += 5;
            } else {
                plan.warnings.add(names[i] + " is not in the LOADING ZONE when AUTO ends: no PARK points.");
            }
            if (!Double.isNaN(run.crossTime)) {
                plan.warnings.add(String.format(Locale.US, "%s crosses to the opponent side at %.1f s (rule G402).", names[i], run.crossTime));
            }
            if (run.parkSafetyUsed) {
                plan.warnings.add(String.format(Locale.US, "%s runs out of time: the park safety takes over at %.1f s.",
                        names[i], AUTO_SECONDS - settings.timing.parkReserve));
            }
            if ((run.routine == Routine.CYCLE || run.routine == Routine.SUPPORT) && plan.robots.size() == 1) {
                plan.warnings.add(run.routine + " is made for two robots: pick the partner routine.");
            }
        }
        if (plan.robots.size() == 2) {
            findContacts(plan);
            if (!plan.contacts.isEmpty()) {
                Contact first = plan.contacts.get(0);
                int more = plan.contacts.size() - 1;
                plan.warnings.add(String.format(Locale.US,
                        "The robots touch at %.1f s near (%.0f, %.0f) for %.1f s%s: change a start or a spot.",
                        first.start, first.x, first.y, first.end - first.start + SAMPLE_PERIOD,
                        more == 0 ? "" : more == 1 ? " and once more later" : " and " + more + " more times later"));
            }
        }
    }

    /** Groups the moments the robots overlap into contacts (gaps under half a second join). */
    private static void findContacts(Plan plan) {
        List<double[]> ours = plan.robots.get(0).samples;
        List<double[]> theirs = plan.robots.get(1).samples;
        int count = Math.min(ours.size(), theirs.size());
        Contact current = null;
        for (int i = 0; i < count; i++) {
            double[] a = ours.get(i);
            double[] b = theirs.get(i);
            if (!robotsOverlap(a, b, BioBuzz.ROBOT_HALF_SIZE)) {
                continue;
            }
            if (current != null && a[0] - current.end <= 0.5) {
                current.end = a[0];
            } else {
                current = new Contact(a[0], (a[1] + b[1]) / 2, (a[2] + b[2]) / 2);
                plan.contacts.add(current);
            }
        }
    }

    /**
     * True when two square robots overlap. Samples are {time, x, y, heading}; half is half the
     * robot side. Separating-axis test on both robots' sides, so corners count too.
     */
    public static boolean robotsOverlap(double[] a, double[] b, double half) {
        double dx = b[1] - a[1];
        double dy = b[2] - a[2];
        if (dx * dx + dy * dy > 8 * half * half) {
            return false;
        }
        double[] axes = {a[3], a[3] + Math.PI / 2, b[3], b[3] + Math.PI / 2};
        for (double axis : axes) {
            double ux = Math.cos(axis);
            double uy = Math.sin(axis);
            double gap = Math.abs(dx * ux + dy * uy);
            if (gap > projectedHalf(a[3], ux, uy, half) + projectedHalf(b[3], ux, uy, half)) {
                return false;
            }
        }
        return true;
    }

    private static double projectedHalf(double heading, double ux, double uy, double half) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return half * (Math.abs(cos * ux + sin * uy) + Math.abs(-sin * ux + cos * uy));
    }

    public static String robotName(int index) {
        return index == 0 ? "BAYMAX" : "Partner";
    }

    /** A chain as x, y, x, y, ... */
    static double[] sample(PathChain chain) {
        List<Vector2d> points = new ArrayList<>();
        for (int index = 0; index < chain.size(); index++) {
            for (int sample = index == 0 ? 0 : 1; sample <= PATH_SAMPLES; sample++) {
                points.add(chain.getPath(index).getCurve().point(sample / (double) PATH_SAMPLES));
            }
        }
        double[] xy = new double[points.size() * 2];
        for (int i = 0; i < points.size(); i++) {
            xy[2 * i] = round(points.get(i).x);
            xy[2 * i + 1] = round(points.get(i).y);
        }
        return xy;
    }

    private static double round(double value) {
        return Math.round(value * 100) / 100.0;
    }
}
