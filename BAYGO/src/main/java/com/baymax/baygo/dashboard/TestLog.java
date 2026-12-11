package com.baymax.baygo.dashboard;

import com.baymax.baygo.follower.PathResult;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * The test log. Like a numbered test in a lab notebook, every OpMode run in which the follower
 * ended at least one path becomes a numbered test: which Tuning values changed since the test
 * before, and how every path ended (distance and heading from its end pose, time, settled or not).
 * The best test of each OpMode (smallest average end error) is marked, and Restore puts the Tuning
 * values back exactly as they were in that test. Kept in tests.json next to the saved values, on
 * the robot and in the laptop app.
 */
public final class TestLog {
    /** Tests kept; older ones are dropped. */
    public static int keep = 100;
    /** Path rows kept per test. */
    private static final int MAX_PATHS = 60;

    private final TuningRegistry tuning;
    private final List<Map<String, Object>> tests = new ArrayList<>();
    private File file;
    private boolean loaded;
    private Map<String, Object> current;
    private List<Map<String, Object>> currentPaths;
    private long currentStart;
    private int nextNumber = 1;

    public TestLog(TuningRegistry tuning) {
        this.tuning = tuning;
    }

    /** Where tests.json lives (null keeps the log in memory only). */
    public synchronized void setFile(File storage) {
        if (storage == null ? file == null : storage.equals(file)) {
            return;
        }
        file = storage;
        loaded = false;
        load();
    }

    // ---------------------------------------------------------------- recording

    /** An OpMode started: a new test begins (it is kept only if a path ends during it). */
    public synchronized void startRun(String opMode) {
        load();
        if (current != null) {
            endRun();
        }
        Map<String, String> values = changedValues();
        Map<String, Object> previous = tests.isEmpty() ? null : tests.get(tests.size() - 1);
        current = new LinkedHashMap<>();
        current.put("number", nextNumber);
        current.put("opMode", opMode == null ? "" : opMode);
        current.put("started", System.currentTimeMillis());
        current.put("values", values);
        current.put("changes", changesSince(previous == null ? null : stringMap(previous.get("values")), values));
        current.put("note", "");
        currentPaths = new ArrayList<>();
        currentStart = System.nanoTime();
    }

    /** A path ended in the running test. */
    public synchronized void record(PathResult result) {
        if (current == null || result == null) {
            return;
        }
        if (currentPaths.size() >= MAX_PATHS) {
            currentPaths.remove(0);
        }
        Map<String, Object> row = new LinkedHashMap<>();
        row.put("name", result.label());
        row.put("error", round(result.positionError, 3));
        row.put("heading", round(Math.toDegrees(result.headingError), 2));
        row.put("seconds", round(result.seconds, 3));
        row.put("ending", result.ending.name());
        currentPaths.add(row);
    }

    /** The OpMode stopped: the test is kept (and written) if any path ended in it. */
    public synchronized void endRun() {
        if (current == null) {
            return;
        }
        Map<String, Object> test = current;
        List<Map<String, Object>> paths = currentPaths;
        current = null;
        currentPaths = null;
        if (paths.isEmpty()) {
            return;
        }
        test.put("seconds", round((System.nanoTime() - currentStart) / 1e9, 1));
        fillStats(test, paths);
        tests.add(test);
        nextNumber = Math.max(nextNumber, number(test) + 1);
        while (tests.size() > Math.max(1, keep)) {
            tests.remove(0);
        }
        write();
    }

    /** The number the running test will get, or -1 when no OpMode is running. */
    public synchronized int currentNumber() {
        return current == null ? -1 : number(current);
    }

    private static void fillStats(Map<String, Object> test, List<Map<String, Object>> paths) {
        double errorSum = 0;
        double worst = 0;
        double headingSum = 0;
        double secondsSum = 0;
        int stuck = 0;
        for (Map<String, Object> path : paths) {
            double error = number(path.get("error"));
            errorSum += error;
            worst = Math.max(worst, error);
            headingSum += Math.abs(number(path.get("heading")));
            secondsSum += number(path.get("seconds"));
            if (!"SETTLED".equals(path.get("ending"))) {
                stuck++;
            }
        }
        int count = paths.size();
        test.put("paths", paths);
        test.put("count", count);
        test.put("meanError", round(errorSum / count, 3));
        test.put("worstError", round(worst, 3));
        test.put("meanHeading", round(headingSum / count, 2));
        test.put("meanSeconds", round(secondsSum / count, 3));
        test.put("notSettled", stuck);
    }

    // ---------------------------------------------------------------- values

    /** Every Tuning value that differs from the code now, id -> text. */
    private Map<String, String> changedValues() {
        Map<String, String> values = new LinkedHashMap<>();
        for (Tunable tunable : tuning.all()) {
            if (tunable.isChanged()) {
                values.put(tunable.getId(), tunable.getText());
            }
        }
        return values;
    }

    private List<Map<String, Object>> changesSince(Map<String, String> before, Map<String, String> now) {
        List<Map<String, Object>> changes = new ArrayList<>();
        Set<String> ids = new LinkedHashSet<>(now.keySet());
        if (before != null) {
            ids.addAll(before.keySet());
        }
        for (String id : ids) {
            String from = before != null && before.containsKey(id) ? before.get(id) : codeValue(id);
            String to = now.containsKey(id) ? now.get(id) : codeValue(id);
            if (!from.equals(to)) {
                Map<String, Object> change = new LinkedHashMap<>();
                change.put("id", id);
                change.put("from", from);
                change.put("to", to);
                changes.add(change);
            }
        }
        return changes;
    }

    private String codeValue(String id) {
        Tunable tunable = tuning.get(id);
        return tunable == null ? "?" : tunable.getDefaultText();
    }

    /**
     * Puts every Tuning value back as it was in that test: the values it had changed get them
     * again, all others go back to the code. Live only; Save keeps them. Returns how many values moved.
     */
    public synchronized int restore(int number) {
        Map<String, Object> test = find(number);
        if (test == null) {
            throw new IllegalArgumentException("no test " + number);
        }
        Map<String, String> values = stringMap(test.get("values"));
        int moved = 0;
        for (Tunable tunable : tuning.all()) {
            String wanted = values.containsKey(tunable.getId()) ? values.get(tunable.getId()) : tunable.getDefaultText();
            if (!wanted.equals(tunable.getText())) {
                try {
                    tuning.set(tunable.getId(), wanted);
                    moved++;
                } catch (IllegalArgumentException ignored) {
                    // A value that no longer fits (its range changed in the code) stays as it is.
                }
            }
        }
        tuning.touch();
        return moved;
    }

    /** A note on a test ("new wheels", "carpet field"...). */
    public synchronized void note(int number, String text) {
        Map<String, Object> test = find(number);
        if (test == null) {
            throw new IllegalArgumentException("no test " + number);
        }
        String clean = text == null ? "" : text.trim();
        test.put("note", clean.length() > 120 ? clean.substring(0, 120) : clean);
        write();
    }

    public synchronized void clear() {
        tests.clear();
        write();
    }

    private Map<String, Object> find(int number) {
        load();
        for (Map<String, Object> test : tests) {
            if (number(test) == number) {
                return test;
            }
        }
        return null;
    }

    // ---------------------------------------------------------------- for the page

    /** {tests (newest first, each with "best" when it is the best of its OpMode), next, running}. */
    public synchronized Map<String, Object> toMap() {
        load();
        Map<String, Integer> best = new LinkedHashMap<>();
        Map<String, Double> bestScore = new LinkedHashMap<>();
        for (Map<String, Object> test : tests) {
            String opMode = String.valueOf(test.get("opMode"));
            double score = number(test.get("meanError")) + 0.02 * number(test.get("meanSeconds"));
            if (!bestScore.containsKey(opMode) || score < bestScore.get(opMode)) {
                bestScore.put(opMode, score);
                best.put(opMode, number(test));
            }
        }
        List<Map<String, Object>> list = new ArrayList<>();
        for (int i = tests.size() - 1; i >= 0; i--) {
            Map<String, Object> copy = new LinkedHashMap<>(tests.get(i));
            String opMode = String.valueOf(copy.get("opMode"));
            copy.put("best", best.containsKey(opMode) && best.get(opMode) == number(copy));
            copy.remove("values");
            list.add(copy);
        }
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("tests", list);
        map.put("next", nextNumber);
        if (current != null) {
            Map<String, Object> running = new LinkedHashMap<>(current);
            running.remove("values");
            running.put("paths", new ArrayList<>(currentPaths));
            map.put("running", running);
        }
        map.put("file", file == null ? "" : file.getPath());
        return map;
    }

    // ---------------------------------------------------------------- file

    @SuppressWarnings("unchecked")
    private void load() {
        if (loaded) {
            return;
        }
        loaded = true;
        tests.clear();
        if (file == null || !file.isFile()) {
            return;
        }
        try (InputStream input = new FileInputStream(file)) {
            byte[] bytes = readAll(input);
            Object parsed = JsonReader.parse(new String(bytes, StandardCharsets.UTF_8));
            if (parsed instanceof Map) {
                Object list = ((Map<String, Object>) parsed).get("tests");
                if (list instanceof List) {
                    for (Object item : (List<Object>) list) {
                        if (item instanceof Map) {
                            tests.add(new LinkedHashMap<>((Map<String, Object>) item));
                        }
                    }
                }
            }
        } catch (IOException | RuntimeException e) {
            tests.clear();
        }
        for (Map<String, Object> test : tests) {
            nextNumber = Math.max(nextNumber, number(test) + 1);
        }
    }

    private void write() {
        if (file == null) {
            return;
        }
        Map<String, Object> root = new LinkedHashMap<>();
        root.put("tests", tests);
        writeJson(file, root);
    }

    static void writeJson(File target, Object value) {
        File folder = target.getParentFile();
        if (folder != null && !folder.isDirectory() && !folder.mkdirs()) {
            return;
        }
        File temporary = new File(target.getPath() + ".tmp");
        try (OutputStream output = new FileOutputStream(temporary)) {
            output.write(Json.toJson(value).getBytes(StandardCharsets.UTF_8));
        } catch (IOException e) {
            return;
        }
        if (target.exists() && !target.delete()) {
            return;
        }
        if (!temporary.renameTo(target)) {
            temporary.delete();
        }
    }

    static byte[] readAll(InputStream input) throws IOException {
        java.io.ByteArrayOutputStream bytes = new java.io.ByteArrayOutputStream();
        byte[] buffer = new byte[8192];
        int count;
        while ((count = input.read(buffer)) > 0) {
            bytes.write(buffer, 0, count);
        }
        return bytes.toByteArray();
    }

    @SuppressWarnings("unchecked")
    private static Map<String, String> stringMap(Object value) {
        Map<String, String> map = new LinkedHashMap<>();
        if (value instanceof Map) {
            for (Map.Entry<String, Object> entry : ((Map<String, Object>) value).entrySet()) {
                map.put(entry.getKey(), String.valueOf(entry.getValue()));
            }
        }
        return map;
    }

    private static int number(Map<String, Object> test) {
        return (int) Math.round(number(test.get("number")));
    }

    static double number(Object value) {
        return value instanceof Number ? ((Number) value).doubleValue() : 0;
    }

    static double round(double value, int decimals) {
        double scale = Math.pow(10, decimals);
        return Math.round(value * scale) / scale;
    }
}
