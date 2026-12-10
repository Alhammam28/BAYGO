package com.baymax.baygo.util;

import com.baymax.baygo.dashboard.BaygoDashboard;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/** A list of checks with a result each (self-test): shown on the Driver Station and the dashboard. */
public class Checklist {
    public enum Status { WAIT, RUN, PASS, WARN, FAIL, SKIP }

    private final String title;
    private final Map<String, Object[]> items = new LinkedHashMap<>();

    public Checklist(String title) {
        this.title = title;
    }

    public void add(String name) {
        set(name, Status.WAIT, "");
    }

    public void set(String name, Status status, String detail) {
        items.put(name, new Object[] {status, detail == null ? "" : detail});
        BaygoDashboard.check(title, name, status.name(), detail);
    }

    public void pass(String name, String detail) {
        set(name, Status.PASS, detail);
    }

    public void warn(String name, String detail) {
        set(name, Status.WARN, detail);
    }

    public void fail(String name, String detail) {
        set(name, Status.FAIL, detail);
    }

    public Status status(String name) {
        Object[] item = items.get(name);
        return item == null ? Status.WAIT : (Status) item[0];
    }

    /** The detail text of a check ("" when there is none). */
    public String detail(String name) {
        Object[] item = items.get(name);
        return item == null ? "" : (String) item[1];
    }

    /** The checks in the order they were added. */
    public List<String> names() {
        return new ArrayList<>(items.keySet());
    }

    public String getTitle() {
        return title;
    }

    public int count(Status status) {
        int count = 0;
        for (Object[] item : items.values()) {
            if (item[0] == status) {
                count++;
            }
        }
        return count;
    }

    public boolean allPassed() {
        return count(Status.FAIL) == 0 && count(Status.WAIT) == 0 && count(Status.RUN) == 0;
    }

    public String summary() {
        return String.format(Locale.US, "%d pass, %d warn, %d fail", count(Status.PASS), count(Status.WARN), count(Status.FAIL));
    }

    /** One line per check, for telemetry. */
    public List<String> lines() {
        List<String> lines = new ArrayList<>();
        for (Map.Entry<String, Object[]> entry : items.entrySet()) {
            lines.add(String.format(Locale.US, "%-4s %s  %s", entry.getValue()[0], entry.getKey(), entry.getValue()[1]));
        }
        return lines;
    }
}
