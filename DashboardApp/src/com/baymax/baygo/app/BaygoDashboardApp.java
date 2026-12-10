package com.baymax.baygo.app;

import com.baymax.baygo.Baygo;
import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.RobotLink;
import com.baymax.baygo.season.biobuzz.BioBuzzFieldDrawing;
import com.baymax.baygo.sim.PracticeRunner;
import com.baymax.baygo.sim.PracticeSession;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.PrintStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * BAYGO Dashboard for Windows. Runs the dashboard on this laptop with the team's own BaygoConfig
 * (Auto Planner, Visualizer, tuning values, field, match logs) and shows it in its own app window.
 * Only the app has the Practice tab (drive the simulated R2 with a gamepad plugged into the laptop)
 * and Robot sync (compare, send and fetch tuning values with the robot on its Wi-Fi). The robot's
 * live dashboard opens in the same window when the laptop is on the robot Wi-Fi.
 *
 * <pre>
 * BAYGO Dashboard.exe                     normal start
 * BAYGO Dashboard.exe --server-only       no window (prints the address)
 *                     --exit-after=20     stop after 20 s (tests)
 *                     --port=8099         first port to try
 *                     --debug-port=9333   remote debugging port for the window (tests)
 *                     --hidden-window     window without showing it (tests)
 * </pre>
 */
public final class BaygoDashboardApp {
    static final int FIRST_PORT = 8099;
    static final int PORT_TRIES = 11;
    private static PrintStream logFile;

    private BaygoDashboardApp() {
    }

    public static void main(String[] args) throws Exception {
        Options options = Options.parse(args);
        File home = folder("APPDATA", "BAYGO");
        openLog(new File(home, "app.log"));
        log("BAYGO Dashboard " + Baygo.VERSION + " starting (Java " + System.getProperty("java.version") + ")");

        int running = findRunningApp(options.port);
        if (running > 0 && !options.serverOnly) {
            log("already running on port " + running + ": opening another window");
            openWindow(address(running), options);
            return;
        }

        BaygoDashboard.tuning().setStorage(new File(home, "laptop-tuning.properties"));
        BaygoConfig.registerTuning();
        BaygoDashboard.setField("BIOBUZZ", BioBuzzFieldDrawing.create());
        BaygoDashboard.setPlanner(BaygoConfig.planner());
        BaygoDashboard.setVisualizer(BaygoConfig.visualizer());
        BaygoDashboard.setPractice(new PracticeRunner(alliance -> new PracticeSession(alliance,
                BaygoConfig.FOLLOWER, BaygoConfig.SHOT, BaygoConfig.CONTROLS, BaygoConfig.DRIVE.strafeMultiplier,
                BaygoConfig.READY)));
        BaygoDashboard.setRobotLink(new RobotLink(BaygoDashboard.tuning()));
        BaygoDashboard.plannerWhileRunning = true;
        BaygoDashboard.opModeChanged("Laptop planner", "IDLE");

        int port = startServer(options.port);
        if (port < 0) {
            fail("Could not start the dashboard: ports " + options.port + " to " + (options.port + PORT_TRIES - 1) + " are busy.");
            return;
        }
        String address = address(port);
        log("dashboard at " + address);

        if (options.serverOnly) {
            System.out.println("BAYGO Dashboard running at " + address);
            System.out.flush();
            sleepSeconds(options.exitAfter > 0 ? options.exitAfter : Double.POSITIVE_INFINITY);
        } else {
            Process window = openWindow(address, options);
            if (window == null) {
                // No Edge or Chrome: the default browser shows it, keep serving for a while.
                sleepSeconds(options.exitAfter > 0 ? options.exitAfter : 8 * 3600);
            } else {
                waitForWindow(window, options);
            }
        }
        BaygoDashboard.stop();
        log("closed");
        System.exit(0);
    }

    // ---------------------------------------------------------------- server

    /** Port of a BAYGO Dashboard app already serving on this computer, or -1. */
    static int findRunningApp(int firstPort) {
        for (int port = firstPort; port < firstPort + PORT_TRIES; port++) {
            String reply = get("http://127.0.0.1:" + port + "/api/planner", 400);
            if (reply != null && reply.contains("\"available\":true")) {
                return port;
            }
        }
        return -1;
    }

    static int startServer(int firstPort) {
        for (int port = firstPort; port < firstPort + PORT_TRIES; port++) {
            if (BaygoDashboard.start(port, true)) {
                return BaygoDashboard.getPort();
            }
            log("port " + port + " is busy");
        }
        return -1;
    }

    static String address(int port) {
        return "http://127.0.0.1:" + port + "/?tab=planner&app=1";
    }

    // ---------------------------------------------------------------- window

    /** Opens the dashboard as an app window (Edge, else Chrome, else the default browser). */
    static Process openWindow(String address, Options options) throws IOException {
        File browser = findBrowser();
        if (browser == null) {
            log("no Edge or Chrome found: opening the default browser");
            new ProcessBuilder("rundll32", "url.dll,FileProtocolHandler", address).start();
            return null;
        }
        File profile = windowProfile(options);
        List<String> command = new ArrayList<>();
        command.add(browser.getPath());
        command.add("--app=" + address);
        command.add("--user-data-dir=" + profile.getPath());
        command.add("--no-first-run");
        command.add("--no-default-browser-check");
        command.add("--disable-background-mode");
        command.add("--start-maximized");
        if (options.debugPort > 0) {
            command.add("--remote-debugging-port=" + options.debugPort);
        }
        if (options.hiddenWindow) {
            command.add("--headless=new");
        }
        log("window: " + browser.getName() + " " + address);
        return new ProcessBuilder(command).redirectErrorStream(true).redirectOutput(new File(profile, "window.log")).start();
    }

    /** Waits until the window is closed (Edge may hand it to a window it already has open). */
    static void waitForWindow(Process window, Options options) throws InterruptedException {
        long started = System.currentTimeMillis();
        window.waitFor();
        File lock = new File(windowProfile(options), "lockfile");
        while (profileInUse(lock)) {
            if (options.exitAfter > 0 && System.currentTimeMillis() - started > options.exitAfter * 1000) {
                return;
            }
            Thread.sleep(1500);
        }
    }

    /** The browser keeps its lockfile open while any of its windows are open. */
    static boolean profileInUse(File lock) {
        return lock.exists() && !lock.delete();
    }

    static File findBrowser() {
        String[] programs = {
                "Microsoft\\Edge\\Application\\msedge.exe",
                "Google\\Chrome\\Application\\chrome.exe"
        };
        String[] roots = {System.getenv("ProgramFiles(x86)"), System.getenv("ProgramFiles"), System.getenv("LOCALAPPDATA")};
        for (String program : programs) {
            for (String root : roots) {
                if (root != null) {
                    File candidate = new File(root, program);
                    if (candidate.isFile()) {
                        return candidate;
                    }
                }
            }
        }
        return null;
    }

    /** The window's browser profile. Test windows get their own, so they never join an open window. */
    static File windowProfile(Options options) {
        boolean test = options.hiddenWindow || options.debugPort > 0;
        File profile = new File(folder("LOCALAPPDATA", "BAYGO"), test ? "window-test" : "window");
        profile.mkdirs();
        return profile;
    }

    // ---------------------------------------------------------------- helpers

    static File folder(String environment, String name) {
        String root = System.getenv(environment);
        File folder = root == null ? new File(System.getProperty("user.home"), "." + name.toLowerCase(Locale.ROOT)) : new File(root, name);
        folder.mkdirs();
        return folder;
    }

    static String get(String address, int timeoutMillis) {
        try {
            HttpURLConnection connection = (HttpURLConnection) new URL(address).openConnection();
            connection.setConnectTimeout(timeoutMillis);
            connection.setReadTimeout(timeoutMillis);
            if (connection.getResponseCode() != 200) {
                return null;
            }
            try (InputStream input = connection.getInputStream()) {
                java.io.ByteArrayOutputStream bytes = new java.io.ByteArrayOutputStream();
                byte[] buffer = new byte[4096];
                int count;
                while ((count = input.read(buffer)) > 0) {
                    bytes.write(buffer, 0, count);
                }
                return new String(bytes.toByteArray(), StandardCharsets.UTF_8);
            }
        } catch (IOException e) {
            return null;
        }
    }

    static void sleepSeconds(double seconds) throws InterruptedException {
        if (Double.isInfinite(seconds)) {
            Thread.currentThread().join();
        }
        Thread.sleep((long) (seconds * 1000));
    }

    static void openLog(File file) {
        try {
            if (file.length() > 512 * 1024) {
                file.delete();
            }
            logFile = new PrintStream(new FileOutputStream(file, true), true, "UTF-8");
        } catch (IOException e) {
            logFile = null;
        }
    }

    static void log(String message) {
        String line = new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()) + "  " + message;
        if (logFile != null) {
            logFile.println(line);
        }
        System.err.println(line);
    }

    static void fail(String message) {
        log(message);
        System.err.println(message);
        System.exit(1);
    }

    /** Command line options. */
    static final class Options {
        boolean serverOnly;
        double exitAfter;
        int port = FIRST_PORT;
        int debugPort;
        /** Tests only: the window runs without being shown. */
        boolean hiddenWindow;

        static Options parse(String[] args) {
            Options options = new Options();
            for (String arg : args) {
                if (arg.equals("--server-only")) {
                    options.serverOnly = true;
                } else if (arg.startsWith("--exit-after=")) {
                    options.exitAfter = Double.parseDouble(arg.substring("--exit-after=".length()));
                } else if (arg.startsWith("--port=")) {
                    options.port = Integer.parseInt(arg.substring("--port=".length()));
                } else if (arg.startsWith("--debug-port=")) {
                    options.debugPort = Integer.parseInt(arg.substring("--debug-port=".length()));
                } else if (arg.equals("--hidden-window")) {
                    options.hiddenWindow = true;
                }
            }
            return options;
        }
    }
}
