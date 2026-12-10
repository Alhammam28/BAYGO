package com.baymax.baygo.dashboard;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.ObstacleRouter;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.paths.PathSketch;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;

import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The dashboard's path Visualizer: draws a {@link PathSketch}, drives it with the real BAYGO
 * follower on a simulated robot (the team's own FollowerConstants), runs its actions with the
 * season's timing, checks it against the field and writes the PathBuilder code (and, when the
 * season supports it, a whole autonomous OpMode).
 */
public class PathVisualizer {
    /** What a season adds: field checks, named poses, obstacles, action timing and auto export. */
    public interface FieldRules {
        /** Problems with a drive on this field. Samples are {time, x, y, heading}. */
        List<Problem> check(List<double[]> samples, String alliance);

        /** Named poses (x, y, heading in degrees), for example the starts and pickups. */
        Map<String, double[]> landmarks();

        /** Obstacles to route around: {centre x, centre y, half x, half y}. */
        List<double[]> obstacles();

        /** Seconds an action takes in the simulation (SHOOT, PICKUP, WAIT...). */
        double actionSeconds(String kind, double requested);

        /** A whole autonomous OpMode for the sketch, or null when the season cannot write one. */
        String autoJava(PathSketch sketch, String alliance, double simulatedSeconds);
    }

    /** One problem, with where and when it starts. */
    public static final class Problem {
        public final String message;
        public final double time;
        public final double x;
        public final double y;

        public Problem(String message, double time, double x, double y) {
            this.message = message;
            this.time = time;
            this.x = x;
            this.y = y;
        }
    }

    private static final double DT = 0.01;
    private static final double SAMPLE_PERIOD = 0.05;

    private final FollowerConstants follower;
    private final FieldRules rules;
    /** Strafe compensation of the drivetrain (MecanumConstants.strafeMultiplier). */
    public double strafeMultiplier;
    /** The simulated robot (the "Simulator" group in Tuning; auto-tune measures it). */
    public SimModel model = SimModel.DEFAULT;
    /** Longest run simulated, seconds. */
    public double timeLimit = 30;
    public double robotSize = 18;

    public PathVisualizer(FollowerConstants follower, double strafeMultiplier, FieldRules rules) {
        this.follower = follower;
        this.strafeMultiplier = strafeMultiplier;
        this.rules = rules;
    }

    /** What the page needs before drawing: robot size, named poses, actions. */
    public String info() {
        Map<String, Object> info = new LinkedHashMap<>();
        info.put("available", true);
        info.put("robotSize", robotSize);
        info.put("landmarks", rules == null ? Collections.emptyMap() : rules.landmarks());
        info.put("maxSegments", PathSketch.MAX_SEGMENTS);
        info.put("maxControls", PathSketch.MAX_CONTROLS);
        info.put("actions", PathSketch.ACTION_KINDS);
        info.put("autoExport", rules != null);
        return Json.toJson(info);
    }

    /** Simulates the sketch (JSON from the page) and answers with the drive, checks and Java code. */
    public synchronized String simulate(String sketchJson) {
        Map<String, Object> data = JsonReader.parseObject(sketchJson);
        PathSketch sketch = PathSketch.fromMap(data);
        String alliance = data.get("alliance") instanceof String ? (String) data.get("alliance") : "RED";
        PathChain whole = sketch.build();

        SimulatedMecanum robot = new SimulatedMecanum();
        model.applyTo(robot, follower);
        robot.strafeMultiplier = strafeMultiplier;
        Follower drive = new Follower(robot, robot, follower, robot.clock);
        drive.setStartingPose(sketch.start);

        List<double[]> samples = new ArrayList<>();
        int count = sketch.segments.size();
        double[] segmentStarts = new double[count];
        double[] segmentEnds = new double[count];
        List<Object> actionTimes = new ArrayList<>();
        List<Object> markerTimes = new ArrayList<>();
        double maxError = 0;
        double[] nextSample = {0};
        boolean finished = true;

        for (int[] group : sketch.driveGroups()) {
            List<String> fired = new ArrayList<>();
            PathChain chain = sketch.build(null, group[0], group[1]);
            drive.followPath(chain);
            double groupStart = robot.clock.seconds();
            int lastIndex = 0;
            segmentStarts[group[0]] = groupStart;
            boolean done = false;
            while (robot.clock.seconds() <= timeLimit + 1e-9) {
                double time = robot.clock.seconds();
                sample(samples, nextSample, time, drive.getPose());
                int local = Math.min(drive.getCurrentPathIndex(), group[1] - group[0] - 1);
                while (lastIndex < local) {
                    segmentEnds[group[0] + lastIndex] = time;
                    segmentStarts[group[0] + lastIndex + 1] = time;
                    lastIndex++;
                }
                PathSketch.Segment segment = sketch.segments.get(group[0] + local);
                for (PathSketch.Marker marker : segment.markers) {
                    String key = (group[0] + local) + ":" + marker.name + ":" + marker.t;
                    if (!fired.contains(key) && drive.getCurrentT() >= marker.t) {
                        fired.add(key);
                        Map<String, Object> item = new LinkedHashMap<>();
                        item.put("segment", group[0] + local);
                        item.put("name", marker.name);
                        item.put("t", round(time));
                        markerTimes.add(item);
                    }
                }
                if (time > groupStart && !drive.isBusy()) {
                    done = true;
                    break;
                }
                if (time - groupStart > 0.05) {
                    maxError = Math.max(maxError, drive.getTranslationalError().norm());
                }
                drive.update();
                robot.step(DT);
            }
            double groupEnd = robot.clock.seconds();
            for (int i = group[0] + lastIndex; i < group[1]; i++) {
                segmentEnds[i] = groupEnd;
                if (i > group[0] + lastIndex) {
                    segmentStarts[i] = groupEnd;
                }
            }
            if (!done) {
                finished = false;
                break;
            }
            // Actions after the last segment of the group: the robot holds its end pose meanwhile.
            int last = group[1] - 1;
            for (PathSketch.Action action : sketch.segments.get(last).actions) {
                double start = robot.clock.seconds();
                double seconds = rules == null ? action.seconds : rules.actionSeconds(action.kind, action.seconds);
                double until = action.kind.equals("WAIT_UNTIL") ? Math.max(start, action.seconds) : start + seconds;
                while (robot.clock.seconds() < until - 1e-9 && robot.clock.seconds() <= timeLimit) {
                    sample(samples, nextSample, robot.clock.seconds(), drive.getPose());
                    drive.update();
                    robot.step(DT);
                }
                Map<String, Object> item = new LinkedHashMap<>();
                item.put("segment", last);
                item.put("kind", action.kind);
                item.put("t0", round(start));
                item.put("t1", round(robot.clock.seconds()));
                actionTimes.add(item);
            }
            if (robot.clock.seconds() > timeLimit) {
                finished = false;
                break;
            }
        }
        Pose end = drive.getPose();
        sample(samples, new double[] {0}, robot.clock.seconds(), end);
        Pose target = whole.getEndPose();
        double endError = Math.hypot(end.x - target.x, end.y - target.y);
        double duration = Math.min(robot.clock.seconds(), timeLimit);

        List<String> warnings = new ArrayList<>();
        List<double[]> marks = new ArrayList<>();
        if (!finished) {
            warnings.add(String.format(Locale.US, "Not finished after %.0f s: check the path and the follower tuning.", timeLimit));
        } else if (endError > 2) {
            warnings.add(String.format(Locale.US, "Ends %.1f in from the target.", endError));
        }
        if (rules != null) {
            for (Problem problem : rules.check(samples, alliance)) {
                warnings.add(problem.message);
                marks.add(new double[] {round(problem.time), round(problem.x), round(problem.y)});
            }
        }

        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("ok", true);
        reply.put("duration", round(duration));
        reply.put("finished", finished);
        reply.put("length", round(whole.length()));
        reply.put("maxError", round(maxError));
        reply.put("endError", round(endError));
        List<Object> segments = new ArrayList<>();
        for (int i = 0; i < count; i++) {
            Map<String, Object> segment = new LinkedHashMap<>();
            segment.put("t0", round(segmentStarts[i]));
            segment.put("t1", round(Math.max(segmentStarts[i], segmentEnds[i])));
            segment.put("length", round(whole.getPath(i).length()));
            segment.put("endHeading", round(Math.toDegrees(whole.getPath(i).getEndPose().heading)));
            segments.add(segment);
        }
        reply.put("segments", segments);
        reply.put("actions", actionTimes);
        reply.put("markers", markerTimes);
        reply.put("samples", samples);
        reply.put("warnings", warnings);
        reply.put("marks", marks);
        reply.put("java", sketch.toJava());
        String auto = rules == null ? null : rules.autoJava(sketch, alliance, duration);
        if (auto != null) {
            reply.put("autoJava", auto);
            reply.put("autoClass", PathSketch.className(sketch.name));
        }
        return Json.toJson(reply);
    }

    /** Segments (Visualizer JSON) that go from {@code from} to {@code to} around the obstacles. */
    public synchronized String route(double fromX, double fromY, double toX, double toY, double endDegrees) {
        ObstacleRouter router = new ObstacleRouter(144, Math.hypot(robotSize, robotSize) / 2 + 2);
        if (rules != null) {
            for (double[] box : rules.obstacles()) {
                router.box(box[0], box[1], box[2], box[3]);
            }
        }
        List<Vector2d> waypoints = router.route(new Vector2d(fromX, fromY), new Vector2d(toX, toY));
        List<Object> segments = new ArrayList<>();
        for (int i = 1; i < waypoints.size(); i++) {
            Vector2d corner = waypoints.get(i);
            Map<String, Object> segment = new LinkedHashMap<>();
            boolean last = i == waypoints.size() - 1;
            if (!last) {
                // A corner: a curve that bends at the waypoint and ends halfway to the next one.
                Vector2d next = waypoints.get(i + 1);
                Vector2d middle = corner.plus(next).times(0.5);
                segment.put("controls", Collections.singletonList(new double[] {round(corner.x), round(corner.y)}));
                segment.put("end", new double[] {round(middle.x), round(middle.y)});
                if (i + 1 == waypoints.size() - 1) {
                    i++;
                    segments.add(withHeading(segment, endDegrees));
                    Map<String, Object> finish = new LinkedHashMap<>();
                    finish.put("controls", Collections.emptyList());
                    finish.put("end", new double[] {round(next.x), round(next.y)});
                    segments.add(withHeading(finish, endDegrees));
                    break;
                }
            } else {
                segment.put("controls", Collections.emptyList());
                segment.put("end", new double[] {round(corner.x), round(corner.y)});
            }
            segments.add(withHeading(segment, endDegrees));
        }
        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("segments", segments);
        reply.put("waypoints", waypoints.size());
        return Json.toJson(reply);
    }

    private static Map<String, Object> withHeading(Map<String, Object> segment, double endDegrees) {
        segment.put("heading", "LINEAR");
        segment.put("deg", round(endDegrees));
        return segment;
    }

    private static void sample(List<double[]> samples, double[] nextSample, double time, Pose pose) {
        if (time >= nextSample[0] - 1e-9) {
            samples.add(new double[] {round(time), round(pose.x), round(pose.y), Math.round(pose.heading * 1000) / 1000.0});
            nextSample[0] = time + SAMPLE_PERIOD;
        }
    }

    private static double round(double value) {
        return Math.round(value * 100) / 100.0;
    }
}
