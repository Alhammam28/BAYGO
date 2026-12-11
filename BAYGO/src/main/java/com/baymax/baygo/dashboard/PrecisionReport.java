package com.baymax.baygo.dashboard;

import com.baymax.baygo.follower.PathResult;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The precision report: after every run, how far the robot stopped from each point it drove to
 * (the end of every path chain: pickups, the shooting spot, PARK), in inches and degrees, green
 * inside the tolerance and red outside it. Each point also keeps its last runs, so a point that is
 * only sometimes off shows up (average, worst, how often inside). Name the chains
 * ({@code PathBuilder.name("first shot")}) so the same point is matched from run to run; unnamed
 * chains are "path 1", "path 2"... in the order they ended. Tuning OpModes ("BAYGO 3 - ...") are
 * left out. Kept in precision.json next to the saved values.
 */
public final class PrecisionReport {
    /** What counts as on target (dashboard group "Precision"). */
    public static class Settings {
        @Tune(min = 0.1, max = 6, step = 0.1, help = "Inside this distance from the end of a path counts as on target (in)")
        public double positionTolerance = 1.0;
        @Tune(degrees = true, min = 0.0087, max = 0.35, step = 0.0087, help = "Inside this heading error counts as on target")
        public double headingTolerance = Math.toRadians(2);
    }

    /** Runs kept for every point. */
    private static final int HISTORY = 30;
    /** Points kept (the oldest are dropped). */
    private static final int MAX_POINTS = 80;
    private static final int MAX_ROWS = 40;

    public final Settings settings = new Settings();
    private final Map<String, Map<String, Object>> points = new LinkedHashMap<>();
    private File file;
    private boolean loaded;
    private String runOpMode;
    private int runTest = -1;
    private boolean recording;
    private final List<Map<String, Object>> runRows = new ArrayList<>();
    private String lastOpMode = "";
    private int lastTest = -1;
    private final List<Map<String, Object>> lastRows = new ArrayList<>();

    public synchronized void setFile(File storage) {
        if (storage == null ? file == null : storage.equals(file)) {
            return;
        }
        file = storage;
        loaded = false;
        load();
    }

    /** True for OpModes that are not real driving (tuning OpModes: "BAYGO 12 - ..."). */
    static boolean isTuningOpMode(String opMode) {
        return opMode != null && opMode.matches("BAYGO \\d+ .*");
    }

    public synchronized void startRun(String opMode, int testNumber) {
        load();
        endRun();
        runOpMode = opMode == null ? "" : opMode;
        runTest = testNumber;
        recording = !isTuningOpMode(runOpMode);
        runRows.clear();
    }

    public synchronized void record(PathResult result) {
        if (!recording || result == null) {
            return;
        }
        boolean positionOk = result.positionError <= settings.positionTolerance;
        boolean headingOk = Math.abs(result.headingError) <= settings.headingTolerance;
        Map<String, Object> row = new LinkedHashMap<>();
        row.put("name", result.label());
        row.put("x", TestLog.round(result.target.x, 2));
        row.put("y", TestLog.round(result.target.y, 2));
        row.put("h", TestLog.round(Math.toDegrees(result.target.heading), 1));
        row.put("error", TestLog.round(result.positionError, 3));
        row.put("heading", TestLog.round(Math.toDegrees(result.headingError), 2));
        row.put("seconds", TestLog.round(result.seconds, 2));
        row.put("ending", result.ending.name());
        row.put("ok", positionOk && headingOk);
        if (runRows.size() >= MAX_ROWS) {
            runRows.remove(0);
        }
        runRows.add(row);

        String key = runOpMode + " / " + result.label();
        Map<String, Object> point = points.remove(key);
        if (point == null) {
            point = new LinkedHashMap<>();
            point.put("opMode", runOpMode);
            point.put("name", result.label());
            point.put("history", new ArrayList<Object>());
        }
        point.put("x", row.get("x"));
        point.put("y", row.get("y"));
        point.put("h", row.get("h"));
        List<Object> history = history(point);
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("error", row.get("error"));
        entry.put("heading", row.get("heading"));
        entry.put("test", runTest);
        entry.put("when", System.currentTimeMillis());
        history.add(entry);
        while (history.size() > HISTORY) {
            history.remove(0);
        }
        points.put(key, point);
        while (points.size() > MAX_POINTS) {
            points.remove(points.keySet().iterator().next());
        }
    }

    public synchronized void endRun() {
        if (!recording) {
            return;
        }
        recording = false;
        if (!runRows.isEmpty()) {
            lastOpMode = runOpMode;
            lastTest = runTest;
            lastRows.clear();
            lastRows.addAll(runRows);
            write();
        }
        runRows.clear();
    }

    public synchronized void clear() {
        points.clear();
        lastRows.clear();
        runRows.clear();
        write();
    }

    /** {tolerance, run (the running or last run, with a row per point), points (with their history numbers)}. */
    public synchronized Map<String, Object> toMap() {
        load();
        Map<String, Object> map = new LinkedHashMap<>();
        Map<String, Object> tolerance = new LinkedHashMap<>();
        tolerance.put("position", settings.positionTolerance);
        tolerance.put("heading", TestLog.round(Math.toDegrees(settings.headingTolerance), 2));
        map.put("tolerance", tolerance);
        Map<String, Object> run = new LinkedHashMap<>();
        boolean live = recording && !runRows.isEmpty();
        run.put("live", live);
        run.put("opMode", live ? runOpMode : lastOpMode);
        run.put("test", live ? runTest : lastTest);
        List<Map<String, Object>> rows = new ArrayList<>();
        for (Map<String, Object> row : live ? runRows : lastRows) {
            Map<String, Object> copy = new LinkedHashMap<>(row);
            // Judged with today's tolerance.
            copy.put("ok", number(copy.get("error")) <= settings.positionTolerance
                    && Math.abs(number(copy.get("heading"))) <= Math.toDegrees(settings.headingTolerance));
            rows.add(copy);
        }
        run.put("rows", rows);
        map.put("run", run);
        List<Map<String, Object>> list = new ArrayList<>();
        for (Map<String, Object> point : points.values()) {
            List<Object> history = history(point);
            if (history.isEmpty()) {
                continue;
            }
            double sum = 0;
            double worst = 0;
            int inside = 0;
            List<Object> recent = new ArrayList<>();
            for (Object item : history) {
                Map<String, Object> entry = asMap(item);
                double error = number(entry.get("error"));
                double heading = Math.abs(number(entry.get("heading")));
                sum += error;
                worst = Math.max(worst, error);
                if (error <= settings.positionTolerance && heading <= Math.toDegrees(settings.headingTolerance)) {
                    inside++;
                }
                recent.add(error);
            }
            Map<String, Object> summary = new LinkedHashMap<>();
            summary.put("opMode", point.get("opMode"));
            summary.put("name", point.get("name"));
            summary.put("x", point.get("x"));
            summary.put("y", point.get("y"));
            summary.put("h", point.get("h"));
            summary.put("runs", history.size());
            summary.put("mean", TestLog.round(sum / history.size(), 3));
            summary.put("worst", TestLog.round(worst, 3));
            summary.put("inside", TestLog.round((double) inside / history.size(), 3));
            summary.put("recent", recent.subList(Math.max(0, recent.size() - 12), recent.size()));
            list.add(summary);
        }
        map.put("points", list);
        return map;
    }

    @SuppressWarnings("unchecked")
    private static List<Object> history(Map<String, Object> point) {
        Object value = point.get("history");
        if (value instanceof List) {
            return (List<Object>) value;
        }
        List<Object> list = new ArrayList<>();
        point.put("history", list);
        return list;
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> asMap(Object value) {
        return value instanceof Map ? (Map<String, Object>) value : new LinkedHashMap<String, Object>();
    }

    private static double number(Object value) {
        return TestLog.number(value);
    }

    // ---------------------------------------------------------------- file

    @SuppressWarnings("unchecked")
    private void load() {
        if (loaded) {
            return;
        }
        loaded = true;
        if (file == null || !file.isFile()) {
            return;
        }
        try (InputStream input = new FileInputStream(file)) {
            Object parsed = JsonReader.parse(new String(TestLog.readAll(input), StandardCharsets.UTF_8));
            if (!(parsed instanceof Map)) {
                return;
            }
            Map<String, Object> root = (Map<String, Object>) parsed;
            points.clear();
            Object list = root.get("points");
            if (list instanceof List) {
                for (Object item : (List<Object>) list) {
                    Map<String, Object> point = new LinkedHashMap<>(asMap(item));
                    points.put(point.get("opMode") + " / " + point.get("name"), point);
                }
            }
            Object last = root.get("last");
            if (last instanceof Map) {
                Map<String, Object> run = (Map<String, Object>) last;
                lastOpMode = String.valueOf(run.get("opMode"));
                lastTest = (int) Math.round(number(run.get("test")));
                lastRows.clear();
                Object rows = run.get("rows");
                if (rows instanceof List) {
                    for (Object row : (List<Object>) rows) {
                        lastRows.add(new LinkedHashMap<>(asMap(row)));
                    }
                }
            }
        } catch (IOException | RuntimeException e) {
            points.clear();
        }
    }

    private void write() {
        if (file == null) {
            return;
        }
        Map<String, Object> root = new LinkedHashMap<>();
        root.put("points", new ArrayList<>(points.values()));
        Map<String, Object> last = new LinkedHashMap<>();
        last.put("opMode", lastOpMode);
        last.put("test", lastTest);
        last.put("rows", lastRows);
        root.put("last", last);
        TestLog.writeJson(file, root);
    }
}
