package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * A path drawn in the BAYGO Visualizer: a start pose and segments, each a line or a Bezier curve
 * with its own heading rule, markers (things to do at a point of the segment) and actions (things
 * to do after it, such as SHOOT). {@link #build()} makes the PathChain the follower drives, and
 * {@link #toJava()} writes the same chain as PathBuilder code.
 */
public final class PathSketch {
    public static final int MAX_SEGMENTS = 40;
    public static final int MAX_CONTROLS = 8;
    /** Actions an auto can run between drives. */
    public static final List<String> ACTION_KINDS = Arrays.asList(
            "SHOOT", "PICKUP", "WAIT", "WAIT_UNTIL", "SPIN_UP", "SPIN_DOWN", "INTAKE_ON", "INTAKE_OFF", "HIVE_TIPPED");

    /** How the robot faces while driving a segment. */
    public enum Heading {
        /** Front points along the path. */
        TANGENT,
        /** Back points along the path (drive backwards). */
        REVERSE_TANGENT,
        /** Always the same heading. */
        CONSTANT,
        /** Turns from the previous heading to {@code degrees} over the segment, the short way. */
        LINEAR,
        /** Front keeps pointing at {@code facing}. */
        FACING_POINT
    }

    /** Something to do when the robot is {@code t} (0 to 1) of the way along a segment. */
    public static final class Marker {
        public final double t;
        public final String name;

        public Marker(double t, String name) {
            this.t = t;
            this.name = name;
        }
    }

    /** Something to do after a segment, for example SHOOT or WAIT 1.5 s. */
    public static final class Action {
        public final String kind;
        /** PICKUP and WAIT: seconds. WAIT_UNTIL: seconds into AUTO. */
        public final double seconds;

        public Action(String kind, double seconds) {
            this.kind = kind;
            this.seconds = seconds;
        }
    }

    /** One line (no controls) or curve (one or more controls) from the previous end to {@code end}. */
    public static final class Segment {
        public final List<Vector2d> controls = new ArrayList<>();
        public Vector2d end;
        public Heading heading = Heading.LINEAR;
        /** CONSTANT: the heading. LINEAR: the heading at the end. In degrees. */
        public double degrees;
        /** FACING_POINT: the field point to face. */
        public Vector2d facing = new Vector2d(72, 72);
        public final List<Marker> markers = new ArrayList<>();
        public final List<Action> actions = new ArrayList<>();

        public Segment(Vector2d end) {
            this.end = end;
        }
    }

    /** Java method name for {@link #toJava()}. */
    public String name = "drawnPath";
    public Pose start = Pose.degrees(9, 9, 0);
    public final List<Segment> segments = new ArrayList<>();

    /** The chain the follower drives (markers are not attached). */
    public PathChain build() {
        return build(null, 0, segments.size());
    }

    /** Segments [from, to) as one chain, with their markers attached when {@code markers} is given. */
    public PathChain build(Markers markers, int from, int to) {
        List<Path> all = paths();
        List<Path> chosen = new ArrayList<>(all.subList(from, to));
        List<PathCallback> callbacks = new ArrayList<>();
        if (markers != null) {
            for (int i = from; i < to; i++) {
                for (Marker marker : segments.get(i).markers) {
                    callbacks.add(PathCallback.atT(i - from, marker.t, markers.get(marker.name)));
                }
            }
        }
        return new PathChain(chosen, callbacks);
    }

    /** Where the robot is at the start of segment {@code index}. */
    public Pose poseBefore(int index) {
        return index == 0 ? start : paths().get(index - 1).getEndPose();
    }

    /**
     * Drives split by actions: each entry is {first segment, last segment + 1}. Segments without
     * actions between them are driven as one chain, so the robot does not stop in between.
     */
    public List<int[]> driveGroups() {
        List<int[]> groups = new ArrayList<>();
        int first = 0;
        for (int i = 0; i < segments.size(); i++) {
            if (!segments.get(i).actions.isEmpty() || i == segments.size() - 1) {
                groups.add(new int[] {first, i + 1});
                first = i + 1;
            }
        }
        return groups;
    }

    public boolean hasMarkers() {
        for (Segment segment : segments) {
            if (!segment.markers.isEmpty()) {
                return true;
            }
        }
        return false;
    }

    public boolean hasActions() {
        for (Segment segment : segments) {
            if (!segment.actions.isEmpty()) {
                return true;
            }
        }
        return false;
    }

    List<Path> paths() {
        if (segments.isEmpty()) {
            throw new IllegalArgumentException("add at least one segment");
        }
        List<Path> paths = new ArrayList<>();
        Pose previous = start;
        for (Segment segment : segments) {
            Path path = new Path(curve(previous.position(), segment), headingRule(segment, previous.heading));
            paths.add(path);
            previous = path.getEndPose();
        }
        return paths;
    }

    private static Curve curve(Vector2d from, Segment segment) {
        if (segment.controls.isEmpty()) {
            return new BezierLine(from, segment.end);
        }
        Vector2d[] points = new Vector2d[segment.controls.size() + 2];
        points[0] = from;
        for (int i = 0; i < segment.controls.size(); i++) {
            points[i + 1] = segment.controls.get(i);
        }
        points[points.length - 1] = segment.end;
        return new BezierCurve(points);
    }

    private static HeadingInterpolator headingRule(Segment segment, double previousHeading) {
        switch (segment.heading) {
            case TANGENT:
                return HeadingInterpolator.tangent();
            case REVERSE_TANGENT:
                return HeadingInterpolator.reversedTangent();
            case CONSTANT:
                return HeadingInterpolator.constant(Math.toRadians(segment.degrees));
            case FACING_POINT:
                return HeadingInterpolator.facingPoint(segment.facing);
            default:
                return HeadingInterpolator.linear(previousHeading, Math.toRadians(segment.degrees));
        }
    }

    // ---------------------------------------------------------------- Java

    /** PathBuilder code that builds exactly {@link #build()} (with markers when there are any). */
    public String toJava() {
        String method = javaName(name);
        String startName = constantName(method) + "_START";
        StringBuilder code = new StringBuilder();
        code.append("// Drawn in the BAYGO Visualizer. Imports: com.baymax.baygo.geometry.Pose,\n");
        code.append("// com.baymax.baygo.geometry.Vector2d, com.baymax.baygo.paths.*\n");
        code.append("public static final Pose ").append(startName).append(" = ").append(new Plain().pose(start)).append(";\n\n");
        code.append("public static PathChain ").append(method).append(hasMarkers() ? "(Markers markers)" : "()").append(" {\n");
        code.append("    return new PathBuilder(").append(startName).append(")\n");
        appendSegments(code, new Plain(), 0, segments.size(), "            ");
        code.append("            .build();\n");
        code.append("}\n");
        return code.toString();
    }

    /**
     * The segments [from, to) as PathBuilder calls (one per line), starting at the pose before
     * {@code from}. Used by {@link #toJava()} and by season exporters that write whole autos.
     */
    public void appendSegments(StringBuilder code, Writer writer, int from, int to, String indent) {
        List<Path> paths = paths();
        Pose previous = poseBefore(from);
        for (int i = from; i < to; i++) {
            Segment segment = segments.get(i);
            Pose end = paths.get(i).getEndPose();
            code.append(indent);
            int controls = segment.controls.size();
            if (controls == 0) {
                code.append(".lineTo(").append(writer.pose(end)).append(")");
            } else if (controls <= 2) {
                code.append(".curveTo(");
                for (Vector2d control : segment.controls) {
                    code.append(writer.control(control)).append(", ");
                }
                code.append(writer.pose(end)).append(")");
            } else {
                code.append(".addPath(new Path(new BezierCurve(").append(writer.point(previous.position()));
                for (Vector2d control : segment.controls) {
                    code.append(", ").append(writer.point(control));
                }
                code.append(", ").append(writer.point(segment.end)).append("), HeadingInterpolator.tangent()))");
            }
            switch (segment.heading) {
                case TANGENT:
                    code.append(".tangentHeading()");
                    break;
                case REVERSE_TANGENT:
                    code.append(".reversedTangentHeading()");
                    break;
                case CONSTANT:
                    code.append(".constantHeading(").append(writer.heading(segment.degrees)).append(")");
                    break;
                case FACING_POINT:
                    code.append(".facingPoint(").append(writer.point(segment.facing)).append(")");
                    break;
                default:
                    if (controls > 2) {
                        code.append(".linearHeading(").append(writer.heading(Math.toDegrees(previous.heading)))
                                .append(", ").append(writer.heading(segment.degrees)).append(")");
                    }
                    break;
            }
            for (Marker marker : segment.markers) {
                code.append("\n").append(indent).append(".atT(").append(number(marker.t))
                        .append(", markers.get(\"").append(marker.name).append("\"))");
            }
            code.append("\n");
            previous = end;
        }
    }

    /** How poses, points and headings are written: as plain numbers or through an alliance helper. */
    public interface Writer {
        String pose(Pose pose);

        String control(Vector2d point);

        String point(Vector2d point);

        String heading(double degrees);
    }

    /** Plain field numbers: Pose.degrees(x, y, h), new Vector2d(x, y). */
    public static final class Plain implements Writer {
        @Override
        public String pose(Pose pose) {
            return "Pose.degrees(" + number(pose.x) + ", " + number(pose.y) + ", " + number(Math.toDegrees(pose.heading)) + ")";
        }

        @Override
        public String control(Vector2d point) {
            return "new Pose(" + number(point.x) + ", " + number(point.y) + ")";
        }

        @Override
        public String point(Vector2d point) {
            return "new Vector2d(" + number(point.x) + ", " + number(point.y) + ")";
        }

        @Override
        public String heading(double degrees) {
            return "Math.toRadians(" + number(degrees) + ")";
        }
    }

    /** Through an alliance helper named {@code side}: side.pose(x, y, h), side.point(x, y), side.heading(h). */
    public static final class Sided implements Writer {
        @Override
        public String pose(Pose pose) {
            return "side.pose(" + number(pose.x) + ", " + number(pose.y) + ", " + number(Math.toDegrees(pose.heading)) + ")";
        }

        @Override
        public String control(Vector2d point) {
            return "side.pose(" + number(point.x) + ", " + number(point.y) + ", 0)";
        }

        @Override
        public String point(Vector2d point) {
            return "side.point(" + number(point.x) + ", " + number(point.y) + ")";
        }

        @Override
        public String heading(double degrees) {
            return "side.heading(" + number(degrees) + ")";
        }
    }

    public static String number(double value) {
        double rounded = Math.round(value * 100) / 100.0;
        if (rounded == Math.rint(rounded)) {
            return String.valueOf((long) rounded);
        }
        String text = String.format(Locale.US, "%.2f", rounded);
        return text.endsWith("0") ? text.substring(0, text.length() - 1) : text;
    }

    public static String javaName(String text) {
        StringBuilder name = new StringBuilder();
        boolean upper = false;
        for (char character : (text == null ? "" : text).toCharArray()) {
            if (Character.isLetterOrDigit(character) && character < 128) {
                if (name.length() == 0 && Character.isDigit(character)) {
                    name.append("path");
                }
                name.append(upper ? Character.toUpperCase(character) : name.length() == 0 ? Character.toLowerCase(character) : character);
                upper = false;
            } else if (name.length() > 0) {
                upper = true;
            }
        }
        return name.length() == 0 ? "drawnPath" : name.toString();
    }

    public static String className(String text) {
        String method = javaName(text);
        return Character.toUpperCase(method.charAt(0)) + method.substring(1);
    }

    static String constantName(String method) {
        return method.replaceAll("([a-z0-9])([A-Z])", "$1_$2").toUpperCase(Locale.ROOT);
    }

    // ---------------------------------------------------------------- reading the dashboard's JSON

    /**
     * From the Visualizer's JSON (already parsed): {name, start: {x, y, h}, segments: [{controls:
     * [[x, y]...], end: [x, y], heading: "TANGENT", deg: 90, face: [x, y], markers: [{t, name}],
     * actions: [{kind, seconds}]}]}. Headings in degrees.
     */
    @SuppressWarnings("unchecked")
    public static PathSketch fromMap(Map<String, Object> map) {
        PathSketch sketch = new PathSketch();
        if (map.get("name") instanceof String) {
            sketch.name = (String) map.get("name");
        }
        Map<String, Object> start = (Map<String, Object>) require(map, "start", Map.class);
        sketch.start = Pose.degrees(coordinate(start.get("x")), coordinate(start.get("y")), finite(start.get("h")));
        List<Object> segments = (List<Object>) require(map, "segments", List.class);
        if (segments.isEmpty() || segments.size() > MAX_SEGMENTS) {
            throw new IllegalArgumentException("a path needs 1 to " + MAX_SEGMENTS + " segments");
        }
        for (Object item : segments) {
            Map<String, Object> data = (Map<String, Object>) item;
            Segment segment = new Segment(point(data.get("end")));
            Object controls = data.get("controls");
            if (controls instanceof List) {
                List<Object> list = (List<Object>) controls;
                if (list.size() > MAX_CONTROLS) {
                    throw new IllegalArgumentException("at most " + MAX_CONTROLS + " control points per segment");
                }
                for (Object control : list) {
                    segment.controls.add(point(control));
                }
            }
            if (data.get("heading") instanceof String) {
                segment.heading = Heading.valueOf(((String) data.get("heading")).toUpperCase(Locale.ROOT));
            }
            if (data.get("deg") != null) {
                segment.degrees = finite(data.get("deg"));
            }
            if (data.get("face") != null) {
                segment.facing = point(data.get("face"));
            }
            if (data.get("markers") instanceof List) {
                for (Object markerItem : (List<Object>) data.get("markers")) {
                    Map<String, Object> marker = (Map<String, Object>) markerItem;
                    double t = finite(marker.get("t"));
                    String name = String.valueOf(marker.get("name"));
                    if (t < 0 || t > 1 || !name.matches("[A-Za-z0-9_ -]{1,30}")) {
                        throw new IllegalArgumentException("a marker needs t from 0 to 1 and a simple name");
                    }
                    segment.markers.add(new Marker(t, name));
                }
            }
            if (data.get("actions") instanceof List) {
                for (Object actionItem : (List<Object>) data.get("actions")) {
                    Map<String, Object> action = (Map<String, Object>) actionItem;
                    String kind = String.valueOf(action.get("kind")).toUpperCase(Locale.ROOT);
                    if (!ACTION_KINDS.contains(kind)) {
                        throw new IllegalArgumentException("unknown action " + kind);
                    }
                    double seconds = action.get("seconds") == null ? 0 : finite(action.get("seconds"));
                    if (seconds < 0 || seconds > 30) {
                        throw new IllegalArgumentException("action seconds must be 0 to 30");
                    }
                    segment.actions.add(new Action(kind, seconds));
                }
            }
            sketch.segments.add(segment);
        }
        return sketch;
    }

    private static Object require(Map<String, Object> map, String key, Class<?> type) {
        Object value = map.get(key);
        if (!type.isInstance(value)) {
            throw new IllegalArgumentException("missing '" + key + "'");
        }
        return value;
    }

    @SuppressWarnings("unchecked")
    private static Vector2d point(Object value) {
        if (!(value instanceof List) || ((List<Object>) value).size() != 2) {
            throw new IllegalArgumentException("a point is [x, y]");
        }
        List<Object> list = (List<Object>) value;
        return new Vector2d(coordinate(list.get(0)), coordinate(list.get(1)));
    }

    private static double coordinate(Object value) {
        double number = finite(value);
        if (number < -24 || number > 168) {
            throw new IllegalArgumentException("points must be on the field (0 to 144 in)");
        }
        return number;
    }

    private static double finite(Object value) {
        if (!(value instanceof Number) || Double.isNaN(((Number) value).doubleValue()) || Double.isInfinite(((Number) value).doubleValue())) {
            throw new IllegalArgumentException("expected a number");
        }
        return ((Number) value).doubleValue();
    }
}
