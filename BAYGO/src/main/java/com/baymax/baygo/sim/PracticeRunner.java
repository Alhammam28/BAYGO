package com.baymax.baygo.sim;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.DashboardPractice;
import com.baymax.baygo.dashboard.JsonReader;
import com.baymax.baygo.util.Alliance;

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
    private Thread thread;

    public PracticeRunner(Factory factory) {
        this.factory = factory;
    }

    @Override
    public synchronized void start(String alliance) {
        stop();
        final PracticeSession created = factory.create("BLUE".equalsIgnoreCase(alliance) ? Alliance.BLUE : Alliance.RED);
        created.setDriverView(driverView);
        created.setDefense(defense);
        session = created;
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
        if (current != null) {
            current.setDefense(on);
        }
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
