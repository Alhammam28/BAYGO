package com.baymax.baygo.dashboard;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.PathChain;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * BAYGO Dashboard: a web page served by the robot for live tuning, graphs and the field.
 * Connect a laptop to the robot Wi-Fi and open {@link #CONTROL_HUB_URL}.
 * <pre>
 * BaygoDashboard.start();                                   // once (BaygoDashboardSetup does it)
 * BaygoDashboard.tune("Flywheel", "BaygoConfig.FLYWHEEL", BaygoConfig.FLYWHEEL);
 * BaygoDashboard.put("flywheel/rpm", flywheel.getRpm());    // anywhere, any time
 * BaygoDashboard.draw("target", FieldShape.circle(x, y, 2).fill("#22c55e"));
 * </pre>
 * Everything is a no-op while the dashboard is not running, so leaving the calls in costs nothing.
 */
public final class BaygoDashboard {
    public static final int DEFAULT_PORT = 8099;
    public static final String CONTROL_HUB_URL = "http://192.168.43.1:" + DEFAULT_PORT;
    /** Size of the robot square drawn on the field (inches). */
    public static double robotSize = 18;

    private static final TuningRegistry TUNING = new TuningRegistry();
    private static final DashboardData DATA = new DashboardData();
    /** Every run with paths becomes a numbered test (Tests tab). */
    private static final TestLog TESTS = new TestLog(TUNING);
    /** How far from each point the robot stopped, run after run (Tests tab). */
    private static final PrecisionReport PRECISION = new PrecisionReport();
    /** What counts as on target in the precision report (Tuning group "Precision"). */
    public static final PrecisionReport.Settings PRECISION_SETTINGS = PRECISION.settings;
    /** Every battery's runs: start voltage, how far it drops, which one needs a charge (Hardware tab). */
    private static final BatteryBook BATTERIES = new BatteryBook();
    /** Tuning group "Batteries". */
    public static final BatteryBook.Settings BATTERY_SETTINGS = BATTERIES.settings;
    /** The Practice tab's driver challenge leaderboards (laptop). */
    private static final Leaderboard CHALLENGES = new Leaderboard();
    private static Follower seenFollower;
    private static int seenResults;
    private static DashboardServer server;
    private static volatile boolean active;
    private static volatile DashboardPlanner planner;
    private static volatile PathVisualizer visualizer;
    private static volatile DashboardPractice practice;
    private static volatile RobotLink robotLink;
    private static PathChain drawnChain;
    private static FieldShape drawnPath;
    /** Where the robot really went: the last few seconds of poses. */
    private static final java.util.ArrayDeque<Vector2d> TRAIL = new java.util.ArrayDeque<>();
    private static double lastTrailTime = Double.NEGATIVE_INFINITY;
    private static final int TRAIL_POINTS = 120;
    private static final double TRAIL_PERIOD = 0.08;

    private BaygoDashboard() {
    }

    // ---------------------------------------------------------------- server

    /** Starts the web server on {@link #DEFAULT_PORT}. Safe to call again. */
    public static boolean start() {
        return start(DEFAULT_PORT);
    }

    /** @param port web port, or 0 for any free port */
    public static boolean start(int port) {
        return start(port, false);
    }

    /** @param localOnly true to accept connections from this computer only (simulations and tests) */
    public static synchronized boolean start(int port, boolean localOnly) {
        if (server != null && server.isRunning()) {
            return true;
        }
        try {
            server = new DashboardServer(port, localOnly, TUNING, DATA);
            active = true;
            TUNING.addObject("Precision", "BaygoDashboard.PRECISION_SETTINGS", PRECISION_SETTINGS);
            TUNING.addObject("Batteries", "BaygoDashboard.BATTERY_SETTINGS", BATTERY_SETTINGS);
            useStorageFolder();
            log("BAYGO Dashboard started on port " + server.getPort());
            return true;
        } catch (IOException e) {
            server = null;
            active = false;
            return false;
        }
    }

    public static synchronized void stop() {
        if (server != null) {
            server.close();
            server = null;
        }
        active = false;
    }

    public static boolean isRunning() {
        return active;
    }

    /** Port in use, or -1 when stopped. */
    public static synchronized int getPort() {
        return server == null ? -1 : server.getPort();
    }

    // ---------------------------------------------------------------- tuning

    public static TuningRegistry tuning() {
        return TUNING;
    }

    /** Makes every public field of a config object editable. See {@link TuningRegistry#addObject}. */
    public static int tune(String group, String javaPath, Object config) {
        return TUNING.addObject(group, javaPath, config);
    }

    /** Makes the public static fields of a class editable. */
    public static int tuneStatics(String group, String javaPath, Class<?> holder) {
        return TUNING.addStatics(group, javaPath, holder);
    }

    public static Tunable tune(Tunable tunable) {
        return TUNING.add(tunable);
    }

    // ---------------------------------------------------------------- auto planner

    /**
     * The planner simulates whole autos, which costs CPU and memory on a Control Hub. By default it
     * waits while an OpMode is RUNNING so it can never slow the robot loop. The laptop app and
     * simulations set this to true.
     */
    public static volatile boolean plannerWhileRunning = false;

    /** The season's Auto Planner (for example new BioBuzzPlanner(...)); null hides the tab. */
    public static void setPlanner(DashboardPlanner seasonPlanner) {
        planner = seasonPlanner;
    }

    public static DashboardPlanner getPlanner() {
        return planner;
    }

    /** The path Visualizer tab (draw a path, see it driven, copy the Java); null hides the tab. */
    public static void setVisualizer(PathVisualizer pathVisualizer) {
        visualizer = pathVisualizer;
    }

    public static PathVisualizer getVisualizer() {
        return visualizer;
    }

    /** The laptop practice simulator (Practice tab); the robot leaves it null. */
    public static void setPractice(DashboardPractice simulator) {
        practice = simulator;
    }

    public static DashboardPractice getPractice() {
        return practice;
    }

    /** Laptop app only: lets the page compare and copy tuning values with the robot. */
    public static void setRobotLink(RobotLink link) {
        robotLink = link;
    }

    public static RobotLink getRobotLink() {
        return robotLink;
    }

    // ---------------------------------------------------------------- values and drawings

    public static void put(String key, double value) {
        if (active) {
            DATA.put(key, value);
        }
    }

    public static void put(String key, boolean value) {
        if (active) {
            DATA.put(key, value);
        }
    }

    /** Text, enums and anything else show as text. */
    public static void put(String key, Object value) {
        if (active) {
            DATA.put(key, value == null ? "null" : value instanceof Number || value instanceof Boolean ? value : String.valueOf(value));
        }
    }

    /** Replaces everything drawn on one layer of the field (for example "target"). */
    public static void draw(String layer, FieldShape... shapes) {
        if (active) {
            DATA.layer(layer, Arrays.asList(shapes));
        }
    }

    public static void draw(String layer, List<FieldShape> shapes) {
        if (active) {
            DATA.layer(layer, new ArrayList<>(shapes));
        }
    }

    public static void clearDrawing(String layer) {
        if (active) {
            DATA.removeLayer(layer);
        }
    }

    /**
     * A value worth putting into Tuning (auto-tune results): the dashboard shows it with an Apply
     * button. {@code id} is the Tuning id, for example "Follower/maxVelocity".
     */
    public static void suggest(String id, double value, String reason) {
        DATA.suggest(id, value, reason);
        log("suggested " + id + " = " + value + (reason == null || reason.isEmpty() ? "" : " (" + reason + ")"));
    }

    public static void clearSuggestions() {
        DATA.clearSuggestion(null);
    }

    static void clearSuggestion(String id) {
        DATA.clearSuggestion(id);
    }

    /** One row of a checklist card (self-test). Status: WAIT, RUN, PASS, WARN, FAIL or SKIP. */
    public static void check(String title, String name, String status, String detail) {
        DATA.check(title, name, status, detail);
    }

    public static void clearChecklist() {
        DATA.clearChecklist();
    }

    // ---------------------------------------------------------------- BAYMAX

    /** A Scan or "satisfied" from the page counts for this long, so an old click does nothing later. */
    private static final long REQUEST_NANOS = 5_000_000_000L;
    private static volatile long scanRequestedAt;
    private static volatile long satisfiedAt;

    /** BAYMAX's report for the page's healthcare panel (com.baymax.baygo.baymax.Baymax sends it). */
    public static void care(java.util.Map<String, Object> report) {
        if (active) {
            DATA.care(report);
        }
    }

    /** Fist bump on the page: "Ba-la-la-la-la". */
    public static void fistBump() {
        if (active) {
            DATA.fistBump();
        }
    }

    /** The page's Scan button: the running OpMode's BAYMAX scans on its next loop. */
    static void requestScan() {
        scanRequestedAt = System.nanoTime();
    }

    /** The page said "I am satisfied with my care". */
    static void requestSatisfied() {
        satisfiedAt = System.nanoTime();
    }

    /** True once per Scan click (made in the last few seconds). BAYMAX calls it. */
    public static synchronized boolean takeScanRequest() {
        boolean fresh = scanRequestedAt != 0 && System.nanoTime() - scanRequestedAt < REQUEST_NANOS;
        scanRequestedAt = 0;
        return fresh;
    }

    /** True once per "I am satisfied with my care" (made in the last few seconds). BAYMAX calls it. */
    public static synchronized boolean takeSatisfied() {
        boolean fresh = satisfiedAt != 0 && System.nanoTime() - satisfiedAt < REQUEST_NANOS;
        satisfiedAt = 0;
        return fresh;
    }

    // ---------------------------------------------------------------- hardware, sections, buttons

    private static final java.util.Map<String, com.baymax.baygo.hardware.PartInfo> PARTS = new java.util.LinkedHashMap<>();
    private static final List<String[]> SECTIONS = new ArrayList<>();
    private static final java.util.concurrent.ConcurrentLinkedQueue<String> PRESSED = new java.util.concurrent.ConcurrentLinkedQueue<>();

    /**
     * A part of the robot for the Hardware tab: what motor, gearbox or servo it is and what that
     * means (ticks, top speed, torque). Configs of BAYGO mechanisms are PartInfo already:
     * {@code BaygoDashboard.part("Turret", BaygoConfig.TURRET)}. Shown live (changes on Tuning show).
     */
    public static void part(String name, com.baymax.baygo.hardware.PartInfo info) {
        synchronized (PARTS) {
            PARTS.put(name, info);
        }
    }

    /** The registered parts with their current values, for the Hardware tab. */
    public static List<java.util.Map<String, Object>> parts() {
        List<java.util.Map<String, Object>> list = new ArrayList<>();
        synchronized (PARTS) {
            for (java.util.Map.Entry<String, com.baymax.baygo.hardware.PartInfo> entry : PARTS.entrySet()) {
                java.util.Map<String, Object> part = new java.util.LinkedHashMap<>();
                part.put("name", entry.getKey());
                try {
                    part.put("info", entry.getValue().partInfo());
                } catch (RuntimeException e) {
                    part.put("info", java.util.Collections.singletonMap("error", String.valueOf(e)));
                }
                list.add(part);
            }
        }
        return list;
    }

    /**
     * A heading on the Tuning panel over these groups, for example
     * {@code section("Mechanisms", "Turret", "Flywheel", "Intake")}. Groups keep their ids, so saved
     * values stay; the page shows each section's groups together under its title.
     */
    public static void section(String title, String... groups) {
        synchronized (SECTIONS) {
            for (int i = 0; i < SECTIONS.size(); i++) {
                if (SECTIONS.get(i)[0].equals(title)) {
                    SECTIONS.remove(i);
                    break;
                }
            }
            String[] entry = new String[groups.length + 1];
            entry[0] = title;
            System.arraycopy(groups, 0, entry, 1, groups.length);
            SECTIONS.add(entry);
        }
        TUNING.touch();
    }

    /** The sections as {title, groups} for the page. */
    public static List<java.util.Map<String, Object>> sections() {
        List<java.util.Map<String, Object>> list = new ArrayList<>();
        synchronized (SECTIONS) {
            for (String[] entry : SECTIONS) {
                java.util.Map<String, Object> section = new java.util.LinkedHashMap<>();
                section.put("title", entry[0]);
                section.put("groups", Arrays.asList(entry).subList(1, entry.length));
                list.add(section);
            }
        }
        return list;
    }

    /**
     * A button on the page for the running OpMode (for example "Turret: mark the right end"); a
     * press comes back through {@link #takeAction()} in the OpMode loop. The buttons go away when
     * the next OpMode starts.
     */
    public static void action(String group, String name, String help) {
        if (active) {
            DATA.action(group, name, help);
        }
    }

    /** The next button pressed on the page, or null. Call once per loop and act on it. */
    public static String takeAction() {
        return PRESSED.poll();
    }

    /** Removes the page's buttons (they are also cleared when an OpMode starts). */
    public static void clearActions() {
        DATA.clearActions();
        PRESSED.clear();
    }

    /** The page pressed a button. */
    static boolean pressAction(String name) {
        if (name == null || !DATA.hasAction(name)) {
            return false;
        }
        PRESSED.add(name);
        return true;
    }

    /** A line in the dashboard log. */
    public static void log(String message) {
        DATA.log(message);
    }

    /** The field drawn under everything (for example BioBuzzFieldDrawing.create()). */
    public static void setField(String name, List<FieldShape> shapes) {
        DATA.field(name, shapes);
    }

    /** Paths that ended since the last call go to the test log and the precision report. */
    private static synchronized void takeResults(Follower follower) {
        if (follower != seenFollower) {
            seenFollower = follower;
            seenResults = 0;
        }
        int count = follower.getPathResultCount();
        if (count <= seenResults) {
            return;
        }
        List<com.baymax.baygo.follower.PathResult> results = follower.getPathResults();
        int fresh = Math.min(count - seenResults, results.size());
        for (com.baymax.baygo.follower.PathResult result : results.subList(results.size() - fresh, results.size())) {
            TESTS.record(result);
            PRECISION.record(result);
        }
        seenResults = count;
    }

    /** tests.json, precision.json and batteries.json live next to the saved Tuning values. */
    private static void useStorageFolder() {
        java.io.File folder = TUNING.getStorage() == null ? null : TUNING.getStorage().getParentFile();
        if (folder != null) {
            TESTS.setFile(new java.io.File(folder, "tests.json"));
            PRECISION.setFile(new java.io.File(folder, "precision.json"));
            BATTERIES.setFile(new java.io.File(folder, "batteries.json"));
            CHALLENGES.setFile(new java.io.File(folder, "challenges.json"));
        }
    }

    /** A battery voltage reading for the battery book (BaygoRobot sends one every loop). */
    public static void battery(double volts) {
        if (active) {
            BATTERIES.sample(volts);
        }
    }

    /** INIT, gamepad Y: the next battery number is in the robot now. Returns it. */
    public static int nextBattery() {
        useStorageFolder();
        return BATTERIES.next();
    }

    /** "#3: ready (13.10 V at the end of its last run)" for telemetry. */
    public static String batteryInRobot() {
        useStorageFolder();
        return BATTERIES.describeInRobot();
    }

    /** The battery book (Hardware tab). */
    public static BatteryBook batteries() {
        return BATTERIES;
    }

    /** The test log (Tests tab). */
    public static TestLog testLog() {
        return TESTS;
    }

    /** The precision report (Tests tab). */
    public static PrecisionReport precision() {
        return PRECISION;
    }

    /** The driver challenge leaderboards (Practice tab, kept in challenges.json on the laptop). */
    public static Leaderboard challenges() {
        useStorageFolder();
        return CHALLENGES;
    }

    /** Called by {@link OpModeWatcher}: shows the OpMode and clears old values when it stops. */
    public static void opModeChanged(String name, String state) {
        if (name == null || name.isEmpty()) {
            DATA.opMode("", "IDLE");
            return;
        }
        boolean starting = state.equals("INIT");
        if (starting) {
            clearActions();
            DATA.clearTelemetry();
            drawnChain = null;
            synchronized (TRAIL) {
                TRAIL.clear();
            }
        }
        DATA.opMode(name, state);
        if (!state.equals("RUNNING")) {
            log(name + " " + state.toLowerCase(java.util.Locale.US));
        }
        // The black box: every OpMode run becomes a match log (Logs tab).
        if (state.equals("RUNNING")) {
            if (MatchRecorder.getFolder() == null && TUNING.getStorage() != null && TUNING.getStorage().getParentFile() != null) {
                MatchRecorder.setFolder(new java.io.File(TUNING.getStorage().getParentFile(), "logs"));
            }
            MatchRecorder.start(DATA, name);
            useStorageFolder();
            TESTS.startRun(name);
            PRECISION.startRun(name, TESTS.currentNumber());
            BATTERIES.startRun(name);
        } else if (!state.equals("INIT")) {
            MatchRecorder.stop();
            clearActions();
            TESTS.endRun();
            PRECISION.endRun();
            BATTERIES.endRun();
        }
    }

    // ---------------------------------------------------------------- ready-made displays

    /** Pose, speed, follower errors, loop time, the robot and its path on the field. Call every loop. */
    public static void showFollower(Follower follower) {
        if (!active) {
            return;
        }
        takeResults(follower);
        Pose pose = follower.getPose();
        Pose velocity = follower.getVelocity();
        DATA.put("robot/x", pose.x);
        DATA.put("robot/y", pose.y);
        DATA.put("robot/heading", Math.toDegrees(pose.heading));
        DATA.put("robot/speed", Math.hypot(velocity.x, velocity.y));
        DATA.put("robot/turnRate", Math.toDegrees(velocity.heading));
        DATA.put("follower/mode", follower.getMode().name());
        DATA.put("follower/busy", follower.isBusy());
        Vector2d error = follower.getTranslationalError();
        DATA.put("follower/translationalError", error == null ? 0 : error.norm());
        DATA.put("follower/headingError", Math.toDegrees(follower.getHeadingError()));
        DATA.put("follower/driveError", follower.getDriveError());
        DATA.put("follower/remaining", follower.getRemainingDistance());
        double loopTime = follower.getLoopTime();
        DATA.put("loop/ms", loopTime * 1000);
        DATA.put("loop/hz", loopTime > 0 ? 1 / loopTime : 0);
        // Problems other libraries leave silent: shown only when they happen.
        if (follower.getBadPoseCount() > 0) {
            DATA.put("problem/badOdometryReadings", follower.getBadPoseCount());
            DATA.put("problem/odometryLost", follower.isPoseLost());
        }
        if (follower.getDuplicateUpdateCount() > 0) {
            DATA.put("problem/updateCalledTwice", follower.getDuplicateUpdateCount());
        }
        if (follower.getRejectedJumpCount() > 0) {
            DATA.put("problem/odometryJumpsIgnored", follower.getRejectedJumpCount());
        }
        if (!follower.isStartingPoseSet()) {
            DATA.put("problem/startPoseNotSet", true);
        }

        DATA.layer("robot", Arrays.asList(FieldShape.robot(pose, robotSize).fill("#F2C230").stroke("#18181A")));
        double now = System.nanoTime() * 1e-9;
        synchronized (TRAIL) {
            if (now - lastTrailTime >= TRAIL_PERIOD) {
                lastTrailTime = now;
                TRAIL.addLast(pose.position());
                while (TRAIL.size() > TRAIL_POINTS) {
                    TRAIL.removeFirst();
                }
                if (TRAIL.size() > 1) {
                    DATA.layer("trail", Arrays.asList(FieldShape.polyline(new ArrayList<>(TRAIL))
                            .stroke("#F2C230").width(0.5).alpha(0.55)));
                }
            }
        }
        PathChain chain = follower.getCurrentChain();
        if (chain != null && follower.isBusy()) {
            if (chain != drawnChain) {
                drawnChain = chain;
                drawnPath = FieldShape.path(chain).stroke("#38bdf8").width(0.7);
            }
            Pose end = chain.getEndPose();
            DATA.layer("path", Arrays.asList(drawnPath,
                    FieldShape.robot(end, robotSize).stroke("#38bdf8").width(0.35).dashed().alpha(0.9)));
        } else if (drawnChain != null) {
            drawnChain = null;
            DATA.removeLayer("path");
        }
    }
}
