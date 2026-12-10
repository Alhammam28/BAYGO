package com.baymax.baygo.dashboard;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** What the robot is showing right now: values, field drawings, log lines and the OpMode. */
final class DashboardData {
    private static final int MAX_LOG = 80;
    /** Every number is also kept for this long, so a graph opened later still shows the past. */
    private static final double HISTORY_SECONDS = 30;
    private static final double HISTORY_PERIOD = 0.05;
    private static final int HISTORY_CAPACITY = (int) Math.ceil(HISTORY_SECONDS / HISTORY_PERIOD) + 2;
    private static final int MAX_HISTORY_KEYS = 200;

    /** Ring buffer of (time, value) samples for one key. */
    private static final class History {
        final double[] times = new double[HISTORY_CAPACITY];
        final double[] values = new double[HISTORY_CAPACITY];
        int start;
        int size;
        double lastTime = Double.NEGATIVE_INFINITY;

        void add(double time, double value) {
            int index = (start + size) % HISTORY_CAPACITY;
            if (size == HISTORY_CAPACITY) {
                start = (start + 1) % HISTORY_CAPACITY;
                index = (start + size - 1) % HISTORY_CAPACITY;
            } else {
                size++;
            }
            times[index] = time;
            values[index] = value;
            lastTime = time;
        }
    }

    private final Map<String, History> history = new LinkedHashMap<>();

    private final Map<String, Object> values = new LinkedHashMap<>();
    private final Map<String, List<FieldShape>> layers = new LinkedHashMap<>();
    private final ArrayDeque<String> log = new ArrayDeque<>();
    private final long startNanos = System.nanoTime();
    private List<FieldShape> field = new ArrayList<>();
    private String fieldName = "";
    private int fieldVersion;
    /** Values worth putting into Tuning, latest per tunable id (from auto-tune OpModes). */
    private final Map<String, Map<String, Object>> suggestions = new LinkedHashMap<>();
    /** A checklist (self-test), name -> {name, status, detail}. */
    private final Map<String, Map<String, Object>> checklist = new LinkedHashMap<>();
    private String checklistTitle = "";
    /** BAYMAX's latest report for the healthcare panel (null until an OpMode with BAYMAX runs). */
    private Map<String, Object> care;
    /** Fist bumps so far: the page plays "Ba-la-la-la-la" each time this goes up. */
    private int fistBumps;
    /** Buttons the running OpMode offers on the page ({group, name, help}). */
    private final List<Map<String, Object>> actions = new ArrayList<>();
    private String opMode = "";
    private String opModeState = "IDLE";
    private int version;
    private int logVersion;

    synchronized void put(String key, Object value) {
        values.put(key, value);
        if (value instanceof Number) {
            record(key, ((Number) value).doubleValue());
        }
        version++;
    }

    private void record(String key, double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return;
        }
        History samples = history.get(key);
        if (samples == null) {
            if (history.size() >= MAX_HISTORY_KEYS) {
                return;
            }
            samples = new History();
            history.put(key, samples);
        }
        double now = seconds();
        if (now - samples.lastTime >= HISTORY_PERIOD) {
            samples.add(now, value);
        }
    }

    private double seconds() {
        return (System.nanoTime() - startNanos) / 1e9;
    }

    /** The last 30 s of the given keys: {"time": now, "series": {key: [[t, v], ...]}}. */
    synchronized String historyJson(List<String> keys) {
        StringBuilder builder = new StringBuilder();
        builder.append("{\"time\":");
        Json.appendNumber(builder, seconds());
        builder.append(",\"series\":{");
        boolean firstKey = true;
        for (String key : keys) {
            History samples = history.get(key);
            if (samples == null) {
                continue;
            }
            if (!firstKey) {
                builder.append(',');
            }
            firstKey = false;
            Json.appendString(builder, key);
            builder.append(":[");
            for (int i = 0; i < samples.size; i++) {
                int index = (samples.start + i) % HISTORY_CAPACITY;
                if (i > 0) {
                    builder.append(',');
                }
                builder.append('[');
                Json.appendNumber(builder, Math.round(samples.times[index] * 1000) / 1000.0);
                builder.append(',');
                Json.appendNumber(builder, samples.values[index]);
                builder.append(']');
            }
            builder.append(']');
        }
        builder.append("}}");
        return builder.toString();
    }

    synchronized void layer(String name, List<FieldShape> shapes) {
        layers.put(name, shapes);
        version++;
    }

    synchronized void removeLayer(String name) {
        if (layers.remove(name) != null) {
            version++;
        }
    }

    synchronized void log(String line) {
        double seconds = (System.nanoTime() - startNanos) * 1e-9;
        log.addLast(String.format(java.util.Locale.US, "%7.1f  %s", seconds, line));
        while (log.size() > MAX_LOG) {
            log.removeFirst();
        }
        logVersion++;
        version++;
    }

    /** OpMode finished: its values and drawings go away (log lines stay). */
    synchronized void clearTelemetry() {
        values.clear();
        layers.clear();
        history.clear();
        care = null;
        version++;
    }

    /** BAYMAX's report (a fresh map each time; it is never changed after this). */
    synchronized void care(Map<String, Object> report) {
        care = report;
        version++;
    }

    synchronized boolean hasCare() {
        return care != null;
    }

    synchronized void fistBump() {
        fistBumps++;
        version++;
    }

    synchronized void action(String group, String name, String help) {
        for (Map<String, Object> action : actions) {
            if (name.equals(action.get("name"))) {
                action.put("group", group);
                action.put("help", help);
                version++;
                return;
            }
        }
        Map<String, Object> action = new LinkedHashMap<>();
        action.put("group", group);
        action.put("name", name);
        action.put("help", help == null ? "" : help);
        actions.add(action);
        version++;
    }

    synchronized boolean hasAction(String name) {
        for (Map<String, Object> action : actions) {
            if (name.equals(action.get("name"))) {
                return true;
            }
        }
        return false;
    }

    synchronized void clearActions() {
        if (!actions.isEmpty()) {
            actions.clear();
            version++;
        }
    }

    synchronized void opMode(String name, String state) {
        opMode = name;
        opModeState = state;
        version++;
    }

    synchronized void field(String name, List<FieldShape> shapes) {
        fieldName = name;
        field = new ArrayList<>(shapes);
        fieldVersion++;
        version++;
    }

    synchronized int getVersion() {
        return version;
    }

    synchronized int getLogVersion() {
        return logVersion;
    }

    synchronized String opModeName() {
        return opMode;
    }

    synchronized String opModeState() {
        return opModeState;
    }

    synchronized String telemetryJson(boolean includeLog) {
        Map<String, Object> packet = new LinkedHashMap<>();
        packet.put("v", version);
        packet.put("time", seconds());
        packet.put("opMode", opMode);
        packet.put("state", opModeState);
        packet.put("fieldVersion", fieldVersion);
        packet.put("values", values);
        Map<String, Object> layerData = new LinkedHashMap<>();
        for (Map.Entry<String, List<FieldShape>> entry : layers.entrySet()) {
            List<Map<String, Object>> shapes = new ArrayList<>();
            for (FieldShape shape : entry.getValue()) {
                shapes.add(shape.data);
            }
            layerData.put(entry.getKey(), shapes);
        }
        packet.put("layers", layerData);
        packet.put("logVersion", logVersion);
        packet.put("suggestions", new ArrayList<>(suggestions.values()));
        Map<String, Object> checks = new LinkedHashMap<>();
        checks.put("title", checklistTitle);
        checks.put("items", new ArrayList<>(checklist.values()));
        packet.put("checklist", checks);
        if (care != null) {
            packet.put("care", care);
        }
        if (!actions.isEmpty()) {
            List<Map<String, Object>> copy = new ArrayList<>();
            for (Map<String, Object> action : actions) {
                copy.add(new LinkedHashMap<>(action));
            }
            packet.put("actions", copy);
        }
        packet.put("fistBumps", fistBumps);
        if (includeLog) {
            packet.put("log", new ArrayList<>(log));
        }
        return Json.toJson(packet);
    }

    synchronized void suggest(String id, double value, String reason) {
        Map<String, Object> suggestion = new LinkedHashMap<>();
        suggestion.put("id", id);
        suggestion.put("value", value);
        suggestion.put("reason", reason == null ? "" : reason);
        suggestions.put(id, suggestion);
        version++;
    }

    synchronized void clearSuggestion(String id) {
        if (id == null) {
            suggestions.clear();
        } else {
            suggestions.remove(id);
        }
        version++;
    }

    synchronized void check(String title, String name, String status, String detail) {
        if (title != null && !title.equals(checklistTitle)) {
            checklistTitle = title;
            checklist.clear();
        }
        Map<String, Object> item = new LinkedHashMap<>();
        item.put("name", name);
        item.put("status", status);
        item.put("detail", detail == null ? "" : detail);
        checklist.put(name, item);
        version++;
    }

    synchronized void clearChecklist() {
        checklist.clear();
        checklistTitle = "";
        version++;
    }

    /** A copy of the current values, for the match recorder. */
    synchronized Map<String, Object> snapshotValues() {
        return new LinkedHashMap<>(values);
    }

    /** A copy of one drawing layer (null when there is none). */
    synchronized List<FieldShape> layerCopy(String name) {
        List<FieldShape> shapes = layers.get(name);
        return shapes == null ? null : new ArrayList<>(shapes);
    }

    /** Log lines written after {@code since} (a log version), oldest first. */
    synchronized List<String> logSince(int since) {
        int fresh = Math.min(logVersion - since, log.size());
        List<String> lines = new ArrayList<>();
        if (fresh <= 0) {
            return lines;
        }
        List<String> all = new ArrayList<>(log);
        return new ArrayList<>(all.subList(all.size() - fresh, all.size()));
    }

    synchronized String fieldJson() {
        Map<String, Object> packet = new LinkedHashMap<>();
        packet.put("name", fieldName);
        packet.put("version", fieldVersion);
        packet.put("size", 144);
        List<Map<String, Object>> shapes = new ArrayList<>();
        for (FieldShape shape : field) {
            shapes.add(shape.data);
        }
        packet.put("shapes", shapes);
        return Json.toJson(packet);
    }
}
