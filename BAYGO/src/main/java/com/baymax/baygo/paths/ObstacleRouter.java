package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Finds a short path around rectangular obstacles (for example the HIVE frame): a visibility
 * graph over the corners of the obstacles grown by the robot's size, then rounded corners so
 * the follower can keep its speed.
 */
public final class ObstacleRouter {
    private final List<double[]> boxes = new ArrayList<>();
    private final double fieldSize;
    /** How much each obstacle grows: the robot's corner radius plus a margin, inches. */
    public double clearance;
    /** Closest a waypoint may get to a wall (the robot's half size), inches. */
    public double wallMargin = 9;
    /** Corner rounding radius, inches. */
    public double cornerRadius = 10;

    public ObstacleRouter(double fieldSize, double clearance) {
        this.fieldSize = fieldSize;
        this.clearance = clearance;
    }

    /** An obstacle by its centre and half sizes. */
    public ObstacleRouter box(double centerX, double centerY, double halfX, double halfY) {
        boxes.add(new double[] {centerX - halfX, centerY - halfY, centerX + halfX, centerY + halfY});
        return this;
    }

    /** Waypoints from start to end, both included; a straight line when nothing is in the way. */
    public List<Vector2d> route(Vector2d start, Vector2d end) {
        List<double[]> grown = grownBoxes(0);
        if (clear(start, end, grown) || insideAny(start, grown) || insideAny(end, grown)) {
            return new ArrayList<>(Arrays.asList(start, end));
        }
        List<Vector2d> nodes = new ArrayList<>();
        nodes.add(start);
        nodes.add(end);
        double push = 2 + cornerRadius * 0.36;
        for (double[] box : grown) {
            double[][] corners = {
                    {box[0] - push, box[1] - push}, {box[2] + push, box[1] - push},
                    {box[0] - push, box[3] + push}, {box[2] + push, box[3] + push}};
            for (double[] corner : corners) {
                if (corner[0] >= wallMargin && corner[0] <= fieldSize - wallMargin
                        && corner[1] >= wallMargin && corner[1] <= fieldSize - wallMargin) {
                    nodes.add(new Vector2d(corner[0], corner[1]));
                }
            }
        }
        int count = nodes.size();
        double[] distance = new double[count];
        int[] previous = new int[count];
        boolean[] done = new boolean[count];
        Arrays.fill(distance, Double.POSITIVE_INFINITY);
        Arrays.fill(previous, -1);
        distance[0] = 0;
        for (int round = 0; round < count; round++) {
            int best = -1;
            for (int i = 0; i < count; i++) {
                if (!done[i] && (best < 0 || distance[i] < distance[best])) {
                    best = i;
                }
            }
            if (best < 0 || Double.isInfinite(distance[best])) {
                break;
            }
            done[best] = true;
            for (int next = 0; next < count; next++) {
                if (done[next] || !clear(nodes.get(best), nodes.get(next), grown)) {
                    continue;
                }
                double through = distance[best] + nodes.get(best).distanceTo(nodes.get(next));
                if (through < distance[next]) {
                    distance[next] = through;
                    previous[next] = best;
                }
            }
        }
        if (previous[1] < 0) {
            return new ArrayList<>(Arrays.asList(start, end));
        }
        List<Vector2d> path = new ArrayList<>();
        for (int at = 1; at >= 0; at = previous[at]) {
            path.add(nodes.get(at));
            if (at == 0) {
                break;
            }
        }
        Collections.reverse(path);
        return path;
    }

    /**
     * A chain through the waypoints with rounded corners. The heading turns from the start
     * heading to the end heading along the way (the short way round).
     */
    public PathChain chain(Pose start, Pose end, List<Vector2d> waypoints) {
        List<Path> paths = new ArrayList<>();
        double total = 0;
        for (int i = 1; i < waypoints.size(); i++) {
            total += waypoints.get(i).distanceTo(waypoints.get(i - 1));
        }
        double turn = MathUtil.angleDifference(end.heading, start.heading);
        double travelled = 0;
        Vector2d from = waypoints.get(0);
        double fromHeading = start.heading;
        for (int i = 1; i < waypoints.size(); i++) {
            Vector2d corner = waypoints.get(i);
            boolean last = i == waypoints.size() - 1;
            if (last) {
                travelled += from.distanceTo(corner);
                paths.add(segment(new BezierLine(from, corner), fromHeading, end.heading));
                break;
            }
            Vector2d next = waypoints.get(i + 1);
            double radius = Math.min(cornerRadius, Math.min(corner.distanceTo(from), corner.distanceTo(next)) / 2);
            Vector2d entry = corner.plus(from.minus(corner).normalized().times(radius));
            Vector2d exit = corner.plus(next.minus(corner).normalized().times(radius));
            travelled += from.distanceTo(entry);
            double entryHeading = MathUtil.normalizeAngle(start.heading + turn * travelled / Math.max(total, 1e-9));
            if (from.distanceTo(entry) > 0.05) {
                paths.add(segment(new BezierLine(from, entry), fromHeading, entryHeading));
            }
            travelled += 2 * radius * 0.9;
            double exitHeading = MathUtil.normalizeAngle(start.heading + turn * Math.min(1, travelled / Math.max(total, 1e-9)));
            paths.add(segment(new BezierCurve(entry, corner, exit), entryHeading, exitHeading));
            from = exit;
            fromHeading = exitHeading;
        }
        return PathChain.of(paths.toArray(new Path[0]));
    }

    private static Path segment(Curve curve, double startHeading, double endHeading) {
        return new Path(curve, HeadingInterpolator.linear(startHeading, endHeading));
    }

    /** True when a chain keeps out of every grown obstacle (minus a small tolerance). */
    public boolean isClear(PathChain chain, double tolerance) {
        List<double[]> grown = grownBoxes(-tolerance);
        for (int i = 0; i < chain.size(); i++) {
            for (int step = 0; step <= 40; step++) {
                if (insideAny(chain.getPath(i).getCurve().point(step / 40.0), grown)) {
                    return false;
                }
            }
        }
        return true;
    }

    private List<double[]> grownBoxes(double extra) {
        List<double[]> grown = new ArrayList<>();
        double grow = clearance + extra;
        for (double[] box : boxes) {
            grown.add(new double[] {box[0] - grow, box[1] - grow, box[2] + grow, box[3] + grow});
        }
        return grown;
    }

    private static boolean insideAny(Vector2d point, List<double[]> grown) {
        for (double[] box : grown) {
            if (point.x > box[0] && point.x < box[2] && point.y > box[1] && point.y < box[3]) {
                return true;
            }
        }
        return false;
    }

    /** Segment-rectangle test (Liang-Barsky clipping against each grown box's interior). */
    private static boolean clear(Vector2d a, Vector2d b, List<double[]> grown) {
        for (double[] box : grown) {
            if (crosses(a, b, box[0] + 1e-6, box[1] + 1e-6, box[2] - 1e-6, box[3] - 1e-6)) {
                return false;
            }
        }
        return true;
    }

    private static boolean crosses(Vector2d a, Vector2d b, double minX, double minY, double maxX, double maxY) {
        double t0 = 0;
        double t1 = 1;
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {a.x - minX, maxX - a.x, a.y - minY, maxY - a.y};
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) {
                if (q[i] < 0) {
                    return false;
                }
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    t0 = Math.max(t0, t);
                } else {
                    t1 = Math.min(t1, t);
                }
                if (t0 > t1) {
                    return false;
                }
            }
        }
        return t1 - t0 > 1e-9;
    }
}
