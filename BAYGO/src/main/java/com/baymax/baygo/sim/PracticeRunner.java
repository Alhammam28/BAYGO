package com.baymax.baygo.sim;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.DashboardPractice;
import com.baymax.baygo.dashboard.Json;
import com.baymax.baygo.dashboard.JsonReader;
import com.baymax.baygo.dashboard.Leaderboard;
import com.baymax.baygo.util.Alliance;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Runs a {@link PracticeSession} at 50 Hz for the dashboard's Practice tab (laptop app). */
public final class PracticeRunner implements DashboardPractice {
    /** Makes a session for an alliance with the team's settings. */
    public interface Factory {
        PracticeSession create(Alliance alliance);
    }

    private static final double DT = 0.02;
    private final Factory factory;
    private volatile PracticeSession session;
    private volatile boolean running;
    private volatile long lastInput;
    private volatile boolean driverView;
    private volatile boolean defense;
    private volatile PracticeChallenge.Kind challenge = PracticeChallenge.Kind.FREE;
    private volatile String driver = "Driver";
    private volatile String lastResult = "";
    private Thread thread;

    public PracticeRunner(Factory factory) {
        this.factory = factory;
    }

    @Override
    public synchronized void start(String alliance) {
        stop();
        final Alliance side = "BLUE".equalsIgnoreCase(alliance) ? Alliance.BLUE : Alliance.RED;
        final PracticeSession created = factory.create(side);
        final PracticeChallenge.Kind kind = challenge;
        final String name = driver;
        created.setDriverView(driverView);
        created.setDefense(defense);
        created.setChallenge(kind);
        session = created;
        lastResult = "";
        running = true;
        lastInput = System.nanoTime();
        BaygoDashboard.opModeChanged("Practice", "INIT");
        BaygoDashboard.opModeChanged("Practice", "RUNNING");
        thread = new Thread(new Runnable() {
            @Override
            public void run() {
                long next = System.nanoTime();
                while (running && !created.isFinished()) {
                    if (System.nanoTime() - lastInput > 500_000_000L) {
                        created.setInput(new double[4], new double[0]);
                    }
                    created.step(DT);
                    next += (long) (DT * 1e9);
                    long wait = next - System.nanoTime();
                    if (wait > 0) {
                        try {
                            Thread.sleep(wait / 1_000_000L, (int) (wait % 1_000_000L));
                        } catch (InterruptedException e) {
                            return;
                        }
                    } else {
                        next = System.nanoTime();
                    }
                }
                if (created.isFinished()) {
                    lastResult = finish(created, kind, name, side);
                }
                running = false;
                BaygoDashboard.opModeChanged("Practice", "STOPPED");
            }
        }, "BAYGO practice");
        thread.setDaemon(true);
        thread.start();
    }

    @Override
    @SuppressWarnings("unchecked")
    public void input(String state) {
        PracticeSession current = session;
        if (current == null || state == null) {
            return;
        }
        Map<String, Object> data = JsonReader.parseObject(state);
        current.setInput(numbers((List<Object>) data.get("axes")), numbers((List<Object>) data.get("buttons")));
        lastInput = System.nanoTime();
    }

    private static double[] numbers(List<Object> values) {
        if (values == null) {
            return new double[0];
        }
        double[] numbers = new double[values.size()];
        for (int i = 0; i < numbers.length; i++) {
            Object value = values.get(i);
            numbers[i] = value instanceof Number ? ((Number) value).doubleValue() : 0;
        }
        return numbers;
    }

    @Override
    public void setDriverView(boolean view) {
        driverView = view;
        PracticeSession current = session;
        if (current != null) {
            current.setDriverView(view);
        }
    }

    @Override
    public void setDefense(boolean on) {
        defense = on;
        PracticeSession current = session;
        // A challenge keeps its own conditions (the defense robot on or off) so results compare.
        if (current != null && current.getChallenge().getKind() == PracticeChallenge.Kind.FREE) {
            current.setDefense(on);
        }
    }

    @Override
    public void setChallenge(String id, String name) {
        challenge = PracticeChallenge.Kind.parse(id);
        driver = Leaderboard.cleanName(name);
    }

    /** The result on the leaderboard and what the page shows: "Score 3: 7.4 s, 1st on the board". */
    private static String finish(PracticeSession finished, PracticeChallenge.Kind kind, String name, Alliance side) {
        PracticeChallenge done = finished.getChallenge();
        String text = done.summary();
        if (kind != PracticeChallenge.Kind.FREE && !Double.isNaN(done.getResult())) {
            int place = BaygoDashboard.challenges().add(kind.name(), kind.lowerIsBetter, name, done.getResult(), side.name());
            text += place == 1 ? ", the best on the board!" : place > 0 ? ", " + ordinal(place) + " on the board"
                    : " (not in the top " + Leaderboard.KEEP + ")";
        }
        BaygoDashboard.put("practice/message", text);
        BaygoDashboard.put("practice/result", text);
        return text;
    }

    /** "1st", "2nd", "3rd", "11th", "22nd". */
    public static String ordinal(int place) {
        int lastTwo = place % 100;
        String suffix = lastTwo >= 11 && lastTwo <= 13 ? "th"
                : place % 10 == 1 ? "st" : place % 10 == 2 ? "nd" : place % 10 == 3 ? "rd" : "th";
        return place + suffix;
    }

    @Override
    public String challengesJson() {
        Leaderboard boards = BaygoDashboard.challenges();
        List<Object> list = new ArrayList<>();
        for (PracticeChallenge.Kind kind : PracticeChallenge.Kind.values()) {
            Map<String, Object> item = new LinkedHashMap<>();
            item.put("id", kind.name());
            item.put("label", kind.label);
            item.put("help", kind.help);
            item.put("seconds", kind.seconds);
            item.put("unit", kind.unit);
            item.put("lowerIsBetter", kind.lowerIsBetter);
            item.put("defense", kind.defense);
            item.put("board", kind == PracticeChallenge.Kind.FREE ? new ArrayList<>() : boards.board(kind.name()));
            list.add(item);
        }
        Map<String, Object> root = new LinkedHashMap<>();
        root.put("challenges", list);
        root.put("selected", challenge.name());
        root.put("driver", driver);
        return Json.toJson(root);
    }

    @Override
    public String lastResult() {
        return lastResult;
    }

    @Override
    public synchronized void stop() {
        running = false;
        if (thread != null) {
            try {
                thread.join(500);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            thread = null;
        }
    }

    @Override
    public boolean isRunning() {
        return running;
    }

    public PracticeSession getSession() {
        return session;
    }
}
