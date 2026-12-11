package com.baymax.baygo.dashboard;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * The battery book. Number your batteries (a label on each) and the robot remembers every one: for
 * each run, the voltage at the start, the lowest it fell to under load and the voltage at the end.
 * From those it says which battery needs a charge before the next match and which one is getting
 * weak: it drops further under the same driving than it used to, or than your best battery (old
 * cells, a loose or damaged connector). Pick the battery in the robot on the dashboard (Hardware
 * tab) or with gamepad1 Y during INIT; the number stays until you change it. Kept in
 * batteries.json next to the saved values.
 */
public final class BatteryBook {
    /** Dashboard group "Batteries". */
    public static class Settings {
        @Tune(min = 1, max = 30, step = 1, help = "How many batteries the team has (gamepad Y goes 1, 2, ... this, then 1)")
        public int batteries = 6;
        @Tune(min = 11, max = 14, step = 0.1, help = "Needs a charge when its last run ended below this (V)")
        public double chargeBelow = 12.6;
        @Tune(min = 6, max = 11, step = 0.1, help = "Fell below this under load: brownout risk (V)")
        public double brownoutBelow = 9.0;
        @Tune(min = 0.1, max = 3, step = 0.1, help = "Weak: drops this much more than it used to, or than your best battery (V)")
        public double weakExtraDrop = 0.7;
        @Tune(min = 1, max = 60, step = 1, help = "Runs shorter than this are not kept (s)")
        public double minRunSeconds = 5;
    }

    /** Runs kept per battery. */
    private static final int KEEP_RUNS = 40;
    /** A reading from INIT this recent counts as the start voltage (the robot was standing still). */
    private static final long REST_READING_NANOS = 60_000_000_000L;

    public final Settings settings = new Settings();
    private final Map<Integer, List<Map<String, Object>>> runs = new TreeMap<>();
    private File file;
    private boolean loaded;
    private int inRobot;

    private boolean running;
    private String runOpMode = "";
    private int runBattery;
    private long runStart;
    private double startVolts = Double.NaN;
    private double minVolts = Double.NaN;
    private double endVolts = Double.NaN;
    private double restVolts = Double.NaN;
    private long restTime;

    public synchronized void setFile(File storage) {
        if (storage == null ? file == null : storage.equals(file)) {
            return;
        }
        file = storage;
        loaded = false;
        load();
    }

    // ---------------------------------------------------------------- choosing the battery

    /** The battery now in the robot (0 = not chosen yet). */
    public synchronized void select(int number) {
        load();
        inRobot = Math.max(0, number);
        if (running) {
            runBattery = inRobot;
        }
        write();
    }

    /** Gamepad Y in INIT: the next number, 1 after the last one. */
    public synchronized int next() {
        load();
        int count = Math.max(1, settings.batteries);
        select(inRobot >= count ? 1 : inRobot + 1);
        return inRobot;
    }

    public synchronized int inRobot() {
        load();
        return inRobot;
    }

    /** "Battery 3: ready (13.1 V at the end of its last run)" for telemetry. */
    public synchronized String describeInRobot() {
        load();
        if (inRobot <= 0) {
            return "not chosen (gamepad1 Y or the dashboard)";
        }
        Map<String, Object> state = state(inRobot, bestRecentDrop(inRobot));
        return "#" + inRobot + ": " + state.get("advice");
    }

    // ---------------------------------------------------------------- recording

    /** A voltage reading (BaygoRobot sends one every loop and in INIT). */
    public synchronized void sample(double volts) {
        if (Double.isNaN(volts) || volts < 1) {
            return;
        }
        if (!running) {
            restVolts = volts;
            restTime = System.nanoTime();
            return;
        }
        if (Double.isNaN(startVolts)) {
            startVolts = volts;
        }
        minVolts = Double.isNaN(minVolts) ? volts : Math.min(minVolts, volts);
        endVolts = volts;
    }

    public synchronized void startRun(String opMode) {
        load();
        endRun();
        running = true;
        runOpMode = opMode == null ? "" : opMode;
        runBattery = inRobot;
        runStart = System.nanoTime();
        boolean restRecent = !Double.isNaN(restVolts) && runStart - restTime < REST_READING_NANOS;
        startVolts = restRecent ? restVolts : Double.NaN;
        minVolts = startVolts;
        endVolts = startVolts;
    }

    public synchronized void endRun() {
        if (!running) {
            return;
        }
        running = false;
        double seconds = (System.nanoTime() - runStart) / 1e9;
        if (runBattery <= 0 || seconds < settings.minRunSeconds || Double.isNaN(startVolts) || Double.isNaN(minVolts)) {
            return;
        }
        Map<String, Object> run = new LinkedHashMap<>();
        run.put("when", System.currentTimeMillis());
        run.put("opMode", runOpMode);
        run.put("seconds", TestLog.round(seconds, 1));
        run.put("start", TestLog.round(startVolts, 2));
        run.put("min", TestLog.round(minVolts, 2));
        run.put("end", TestLog.round(endVolts, 2));
        List<Map<String, Object>> list = runs.get(runBattery);
        if (list == null) {
            list = new ArrayList<>();
            runs.put(runBattery, list);
        }
        list.add(run);
        while (list.size() > KEEP_RUNS) {
            list.remove(0);
        }
        restVolts = endVolts;
        restTime = System.nanoTime();
        write();
    }

    /** Deletes the runs of one battery (a new battery got its number). */
    public synchronized void forget(int number) {
        load();
        runs.remove(number);
        write();
    }

    // ---------------------------------------------------------------- judging

    private double recentDrop(List<Map<String, Object>> list) {
        return averageDrop(list, Math.max(0, list.size() - 3), list.size());
    }

    private double averageDrop(List<Map<String, Object>> list, int from, int to) {
        double sum = 0;
        int count = 0;
        for (int i = from; i < to; i++) {
            sum += TestLog.number(list.get(i).get("start")) - TestLog.number(list.get(i).get("min"));
            count++;
        }
        return count == 0 ? Double.NaN : sum / count;
    }

    /** The smallest recent drop of the other batteries (NaN when there is none). */
    private double bestRecentDrop(int except) {
        double best = Double.NaN;
        for (Map.Entry<Integer, List<Map<String, Object>>> entry : runs.entrySet()) {
            if (entry.getKey() == except || entry.getValue().isEmpty()) {
                continue;
            }
            double drop = recentDrop(entry.getValue());
            if (Double.isNaN(best) || drop < best) {
                best = drop;
            }
        }
        return best;
    }

    private Map<String, Object> state(int number, double bestOther) {
        Map<String, Object> state = new LinkedHashMap<>();
        List<Map<String, Object>> list = runs.get(number);
        state.put("number", number);
        if (list == null || list.isEmpty()) {
            state.put("runs", 0);
            state.put("status", "NEW");
            state.put("advice", "no runs yet");
            return state;
        }
        Map<String, Object> last = list.get(list.size() - 1);
        double start = TestLog.number(last.get("start"));
        double min = TestLog.number(last.get("min"));
        double end = TestLog.number(last.get("end"));
        double recent = recentDrop(list);
        double early = list.size() >= 6 ? averageDrop(list, 0, 3) : Double.NaN;
        state.put("runs", list.size());
        state.put("start", start);
        state.put("min", min);
        state.put("end", end);
        state.put("drop", TestLog.round(start - min, 2));
        state.put("recentDrop", TestLog.round(recent, 2));
        state.put("lastUsed", last.get("when"));
        state.put("lastOpMode", last.get("opMode"));
        String status;
        String advice;
        if (min < settings.brownoutBelow) {
            status = "WEAK";
            advice = String.format(Locale.US, "fell to %.1f V in its last run: brownout risk. Check it, keep it for practice", min);
        } else if (!Double.isNaN(early) && recent - early >= settings.weakExtraDrop) {
            status = "WEAK";
            advice = String.format(Locale.US, "drops %.1f V more than it used to: old cells or a loose connector", recent - early);
        } else if (!Double.isNaN(bestOther) && recent - bestOther >= settings.weakExtraDrop) {
            status = "WEAK";
            advice = String.format(Locale.US, "drops %.1f V more than your best battery: old cells or a loose connector", recent - bestOther);
        } else if (end < settings.chargeBelow) {
            status = "CHARGE";
            advice = String.format(Locale.US, "charge it: ended its last run at %.2f V", end);
        } else {
            status = "OK";
            advice = String.format(Locale.US, "ready (%.2f V at the end of its last run)", end);
        }
        state.put("status", status);
        state.put("advice", advice);
        return state;
    }

    /** {inRobot, count, batteries: [...], running} for the Hardware tab. */
    public synchronized Map<String, Object> toMap() {
        load();
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("inRobot", inRobot);
        map.put("count", Math.max(1, settings.batteries));
        List<Map<String, Object>> list = new ArrayList<>();
        java.util.Set<Integer> numbers = new java.util.TreeSet<>(runs.keySet());
        for (int i = 1; i <= Math.max(1, settings.batteries); i++) {
            numbers.add(i);
        }
        for (int number : numbers) {
            Map<String, Object> state = state(number, bestRecentDrop(number));
            state.put("inRobot", number == inRobot);
            list.add(state);
        }
        map.put("batteries", list);
        if (running) {
            Map<String, Object> live = new LinkedHashMap<>();
            live.put("opMode", runOpMode);
            live.put("battery", runBattery);
            live.put("start", Double.isNaN(startVolts) ? null : TestLog.round(startVolts, 2));
            live.put("min", Double.isNaN(minVolts) ? null : TestLog.round(minVolts, 2));
            live.put("now", Double.isNaN(endVolts) ? null : TestLog.round(endVolts, 2));
            map.put("running", live);
        }
        return map;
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
            inRobot = (int) Math.round(TestLog.number(root.get("inRobot")));
            runs.clear();
            Object batteries = root.get("batteries");
            if (batteries instanceof Map) {
                for (Map.Entry<String, Object> entry : ((Map<String, Object>) batteries).entrySet()) {
                    List<Map<String, Object>> list = new ArrayList<>();
                    if (entry.getValue() instanceof List) {
                        for (Object run : (List<Object>) entry.getValue()) {
                            if (run instanceof Map) {
                                list.add(new LinkedHashMap<>((Map<String, Object>) run));
                            }
                        }
                    }
                    runs.put(Integer.parseInt(entry.getKey()), list);
                }
            }
        } catch (IOException | RuntimeException e) {
            runs.clear();
        }
    }

    private void write() {
        if (file == null) {
            return;
        }
        Map<String, Object> root = new LinkedHashMap<>();
        root.put("inRobot", inRobot);
        Map<String, Object> batteries = new LinkedHashMap<>();
        for (Map.Entry<Integer, List<Map<String, Object>>> entry : runs.entrySet()) {
            batteries.put(String.valueOf(entry.getKey()), entry.getValue());
        }
        root.put("batteries", batteries);
        TestLog.writeJson(file, root);
    }
}
