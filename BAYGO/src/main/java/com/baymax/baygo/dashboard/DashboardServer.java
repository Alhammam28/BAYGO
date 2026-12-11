package com.baymax.baygo.dashboard;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.UnsupportedEncodingException;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketException;
import java.net.URLDecoder;
import java.nio.charset.Charset;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.ThreadFactory;
import java.util.concurrent.atomic.AtomicInteger;

/**
 * Tiny web server for the dashboard page and its API. Plain sockets, no libraries, so it runs the
 * same on the Control Hub and in unit tests. Live data goes out as Server-Sent Events.
 */
final class DashboardServer {
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final Charset LATIN1 = Charset.forName("ISO-8859-1");
    private static final int MAX_HEADER_BYTES = 16 * 1024;
    private static final int MAX_BODY_BYTES = 64 * 1024;
    private static final int MAX_STREAMS = 6;
    private static final long STREAM_PERIOD_MS = 50;
    private static final long PING_PERIOD_MS = 2000;

    private final ServerSocket serverSocket;
    private final TuningRegistry tuning;
    private final DashboardData data;
    private final ExecutorService workers;
    private final AtomicInteger streams = new AtomicInteger();
    private final Map<String, byte[]> resources = new HashMap<>();
    private volatile boolean running = true;

    /** @param localOnly true: only this computer can connect (tests); false: the whole robot network */
    DashboardServer(int port, boolean localOnly, TuningRegistry tuning, DashboardData data) throws IOException {
        this.tuning = tuning;
        this.data = data;
        serverSocket = new ServerSocket();
        serverSocket.setReuseAddress(true);
        serverSocket.bind(localOnly
                ? new InetSocketAddress(java.net.InetAddress.getByName("127.0.0.1"), port)
                : new InetSocketAddress(port));
        workers = Executors.newCachedThreadPool(new ThreadFactory() {
            private final AtomicInteger count = new AtomicInteger();

            @Override
            public Thread newThread(Runnable runnable) {
                Thread thread = new Thread(runnable, "BAYGO dashboard " + count.incrementAndGet());
                thread.setDaemon(true);
                return thread;
            }
        });
        Thread acceptor = new Thread(new Runnable() {
            @Override
            public void run() {
                acceptLoop();
            }
        }, "BAYGO dashboard server");
        acceptor.setDaemon(true);
        acceptor.start();
    }

    int getPort() {
        return serverSocket.getLocalPort();
    }

    boolean isRunning() {
        return running;
    }

    void close() {
        running = false;
        try {
            serverSocket.close();
        } catch (IOException ignored) {
            // closing anyway
        }
        workers.shutdownNow();
    }

    private void acceptLoop() {
        while (running) {
            try {
                final Socket socket = serverSocket.accept();
                workers.execute(new Runnable() {
                    @Override
                    public void run() {
                        handle(socket);
                    }
                });
            } catch (IOException e) {
                if (!running) {
                    return;
                }
            } catch (RuntimeException e) {
                if (!running) {
                    return;
                }
            }
        }
    }

    // ---------------------------------------------------------------- one request

    private void handle(Socket socket) {
        try {
            socket.setTcpNoDelay(true);
            socket.setSoTimeout(10000);
            InputStream input = new BufferedInputStream(socket.getInputStream());
            OutputStream output = socket.getOutputStream();
            String head = readHead(input);
            if (head == null) {
                return;
            }
            String[] lines = head.split("\r\n");
            String[] requestLine = lines[0].split(" ");
            if (requestLine.length < 2) {
                send(output, 400, "text/plain", "bad request");
                return;
            }
            String method = requestLine[0].toUpperCase(Locale.US);
            String target = requestLine[1];
            int contentLength = 0;
            for (int i = 1; i < lines.length; i++) {
                int colon = lines[i].indexOf(':');
                if (colon > 0 && lines[i].substring(0, colon).trim().equalsIgnoreCase("content-length")) {
                    contentLength = Integer.parseInt(lines[i].substring(colon + 1).trim());
                }
            }
            if (contentLength > MAX_BODY_BYTES) {
                send(output, 413, "text/plain", "too large");
                return;
            }
            byte[] body = readBody(input, contentLength);
            String path = target;
            Map<String, String> parameters = new HashMap<>();
            int question = target.indexOf('?');
            if (question >= 0) {
                path = target.substring(0, question);
                parseForm(target.substring(question + 1), parameters);
            }
            if (body.length > 0) {
                parseForm(new String(body, UTF8), parameters);
            }
            route(method, path, parameters, socket, output);
        } catch (IOException ignored) {
            // browser went away
        } catch (RuntimeException e) {
            // never let one bad request stop the server
        } finally {
            try {
                socket.close();
            } catch (IOException ignored) {
                // already closed
            }
        }
    }

    private void route(String method, String path, Map<String, String> parameters, Socket socket, OutputStream output)
            throws IOException {
        if (method.equals("OPTIONS")) {
            send(output, 204, "text/plain", "");
            return;
        }
        if (handleExtra(method, path, parameters, output)) {
            return;
        }
        if (method.equals("GET")) {
            switch (path) {
                case "/":
                case "/index.html":
                    sendResource(output, "index.html", "text/html; charset=utf-8");
                    return;
                case "/app.js":
                    sendResource(output, "app.js", "application/javascript; charset=utf-8");
                    return;
                case "/style.css":
                    sendResource(output, "style.css", "text/css; charset=utf-8");
                    return;
                case "/favicon.svg":
                case "/favicon.ico":
                    sendResource(output, "favicon.svg", "image/svg+xml");
                    return;
                case "/manifest.json":
                    sendResource(output, "manifest.json", "application/manifest+json");
                    return;
                case "/summary":
                    // A printable one-page software summary for judges and the portfolio.
                    send(output, 200, "text/html; charset=utf-8", JudgesSummary.html(BaygoDashboard.getPractice()));
                    return;
                case "/api/state":
                    send(output, 200, "application/json; charset=utf-8", stateJson());
                    return;
                case "/api/telemetry":
                    send(output, 200, "application/json; charset=utf-8", data.telemetryJson(true));
                    return;
                case "/api/field":
                    send(output, 200, "application/json; charset=utf-8", data.fieldJson());
                    return;
                case "/api/history":
                    String keys = parameters.get("keys");
                    java.util.List<String> keyList = keys == null || keys.isEmpty()
                            ? new java.util.ArrayList<String>()
                            : java.util.Arrays.asList(keys.split(","));
                    send(output, 200, "application/json; charset=utf-8", data.historyJson(keyList));
                    return;
                case "/api/export":
                    send(output, 200, "text/plain; charset=utf-8", tuning.toJava());
                    return;
                case "/api/stream":
                    stream(socket, output);
                    return;
                case "/api/planner":
                    send(output, 200, "application/json; charset=utf-8", plannerJson());
                    return;
                case "/api/visualizer":
                    PathVisualizer pathVisualizer = BaygoDashboard.getVisualizer();
                    send(output, 200, "application/json; charset=utf-8",
                            pathVisualizer == null ? "{\"available\":false}" : pathVisualizer.info());
                    return;
                case "/api/plan":
                    DashboardPlanner planner = BaygoDashboard.getPlanner();
                    if (planner == null) {
                        sendError(output, 404, "no Auto Planner on this robot");
                        return;
                    }
                    if (plannerMustWait(output)) {
                        return;
                    }
                    send(output, 200, "application/json; charset=utf-8", planner.plan(parameters));
                    return;
                default:
                    String fieldImageType = fieldImageType(path);
                    if (fieldImageType != null) {
                        sendResource(output, path.substring(1), fieldImageType);
                        return;
                    }
                    send(output, 404, "text/plain", "not found: " + path);
                    return;
            }
        }
        if (method.equals("POST")) {
            switch (path) {
                case "/api/set":
                    try {
                        Tunable changed = tuning.set(parameters.get("id"), parameters.get("value"));
                        Map<String, Object> reply = new LinkedHashMap<>();
                        reply.put("ok", true);
                        reply.put("item", itemMap(changed));
                        reply.put("version", tuning.getVersion());
                        send(output, 200, "application/json; charset=utf-8", Json.toJson(reply));
                    } catch (IllegalArgumentException e) {
                        sendError(output, 400, e.getMessage());
                    }
                    return;
                case "/api/reset":
                    String id = parameters.get("id");
                    if (id == null || id.isEmpty()) {
                        tuning.resetAll();
                        BaygoDashboard.log("all values back to the code");
                    } else {
                        tuning.reset(id);
                    }
                    send(output, 200, "application/json; charset=utf-8", stateJson());
                    return;
                case "/api/save":
                    try {
                        int count = tuning.save();
                        BaygoDashboard.log("saved " + count + " values on the robot");
                        Map<String, Object> reply = new LinkedHashMap<>();
                        reply.put("ok", true);
                        reply.put("saved", count);
                        reply.put("file", tuning.getStorage() == null ? "" : tuning.getStorage().getPath());
                        send(output, 200, "application/json; charset=utf-8", Json.toJson(reply));
                    } catch (IOException e) {
                        sendError(output, 500, "could not save: " + e.getMessage());
                    }
                    return;
                case "/api/plan/spot":
                    DashboardPlanner spotPlanner = BaygoDashboard.getPlanner();
                    if (spotPlanner == null) {
                        sendError(output, 404, "no Auto Planner on this robot");
                        return;
                    }
                    if (plannerMustWait(output)) {
                        return;
                    }
                    try {
                        double x = Double.parseDouble(parameters.get("x"));
                        double y = Double.parseDouble(parameters.get("y"));
                        if (spotPlanner.moveSpot(parameters.get("spot"), x, y, parameters)) {
                            tuning.touch();
                        }
                        send(output, 200, "application/json; charset=utf-8", spotPlanner.plan(parameters));
                    } catch (RuntimeException e) {
                        sendError(output, 400, "bad spot: " + e.getMessage());
                    }
                    return;
                case "/api/visualizer/simulate":
                    PathVisualizer drawing = BaygoDashboard.getVisualizer();
                    if (drawing == null) {
                        sendError(output, 404, "no Visualizer on this robot");
                        return;
                    }
                    if (plannerMustWait(output)) {
                        return;
                    }
                    try {
                        send(output, 200, "application/json; charset=utf-8", drawing.simulate(parameters.get("sketch")));
                    } catch (RuntimeException e) {
                        sendError(output, 400, "bad path: " + e.getMessage());
                    }
                    return;
                case "/api/forget":
                    tuning.forgetSaved();
                    BaygoDashboard.log("saved values deleted, back to the code");
                    send(output, 200, "application/json; charset=utf-8", stateJson());
                    return;
                default:
                    send(output, 404, "text/plain", "not found: " + path);
                    return;
            }
        }
        send(output, 405, "text/plain", "method not allowed");
    }

    private Map<String, Object> itemMap(Tunable tunable) {
        Map<String, Object> map = tunable.toMap();
        map.put("saved", tuning.savedIds().contains(tunable.getId()));
        return map;
    }

    /** Logs, suggestions, profiles, robot link, practice and routing. True when handled. */
    private boolean handleExtra(String method, String path, Map<String, String> parameters, OutputStream output) throws IOException {
        boolean get = method.equals("GET");
        boolean post = method.equals("POST");
        String json = "application/json; charset=utf-8";
        try {
            if (get && path.equals("/api/logs")) {
                Map<String, Object> reply = new LinkedHashMap<>();
                java.io.File folder = MatchRecorder.getFolder();
                reply.put("folder", folder == null ? "" : folder.getPath());
                reply.put("logs", MatchRecorder.describe(MatchRecorder.list()));
                send(output, 200, json, Json.toJson(reply));
                return true;
            }
            if (get && path.equals("/api/logs/get")) {
                java.io.File file = MatchRecorder.find(parameters.get("name"));
                if (file == null) {
                    sendError(output, 404, "no such log");
                } else {
                    send(output, 200, "text/plain; charset=utf-8", readFile(file));
                }
                return true;
            }
            if (post && path.equals("/api/logs/delete")) {
                java.io.File file = MatchRecorder.find(parameters.get("name"));
                boolean deleted = file != null && !file.equals(MatchRecorder.currentFile()) && file.delete();
                send(output, deleted ? 200 : 404, json, "{\"ok\":" + deleted + "}");
                return true;
            }
            if (post && path.equals("/api/suggestions/clear")) {
                String id = parameters.get("id");
                if (id == null || id.isEmpty()) {
                    BaygoDashboard.clearSuggestions();
                } else {
                    BaygoDashboard.clearSuggestion(id);
                }
                send(output, 200, json, "{\"ok\":true}");
                return true;
            }
            if (get && path.equals("/api/hardware")) {
                Map<String, Object> reply = new LinkedHashMap<>();
                reply.put("parts", BaygoDashboard.parts());
                java.util.List<Map<String, Object>> motors = new java.util.ArrayList<>();
                for (com.baymax.baygo.hardware.MotorModel model : com.baymax.baygo.hardware.MotorModel.values()) {
                    if (!model.isCustom()) {
                        motors.add(model.toMap());
                    }
                }
                java.util.List<Map<String, Object>> servos = new java.util.ArrayList<>();
                for (com.baymax.baygo.hardware.ServoModel model : com.baymax.baygo.hardware.ServoModel.values()) {
                    if (!model.isCustom()) {
                        servos.add(model.toMap());
                    }
                }
                reply.put("motors", motors);
                reply.put("servos", servos);
                send(output, 200, json, Json.toJson(reply));
                return true;
            }
            if (post && path.equals("/api/action")) {
                boolean pressed = BaygoDashboard.pressAction(parameters.get("name"));
                send(output, pressed ? 200 : 404, json, "{\"ok\":" + pressed + "}");
                return true;
            }
            if (post && (path.equals("/api/baymax/scan") || path.equals("/api/baymax/satisfied"))) {
                if (path.endsWith("scan")) {
                    BaygoDashboard.requestScan();
                } else {
                    BaygoDashboard.requestSatisfied();
                }
                // patient: an OpMode with BAYMAX has sent a report (it answers on its next loop).
                send(output, 200, json, "{\"ok\":true,\"patient\":" + data.hasCare() + "}");
                return true;
            }
            if (get && path.equals("/api/tests")) {
                send(output, 200, json, Json.toJson(BaygoDashboard.testLog().toMap()));
                return true;
            }
            if (post && path.startsWith("/api/tests/")) {
                Map<String, Object> reply = new LinkedHashMap<>();
                try {
                    String numberText = parameters.get("number");
                    int number = numberText == null || numberText.isEmpty() ? -1 : Integer.parseInt(numberText.trim());
                    switch (path) {
                        case "/api/tests/restore":
                            int moved = BaygoDashboard.testLog().restore(number);
                            BaygoDashboard.log("test " + number + " restored: " + moved + " values changed (Save keeps them)");
                            reply.put("moved", moved);
                            break;
                        case "/api/tests/note":
                            BaygoDashboard.testLog().note(number, parameters.get("text"));
                            break;
                        case "/api/tests/clear":
                            BaygoDashboard.testLog().clear();
                            break;
                        default:
                            return false;
                    }
                } catch (IllegalArgumentException e) {
                    sendError(output, 400, e.getMessage());
                    return true;
                }
                reply.put("ok", true);
                send(output, 200, json, Json.toJson(reply));
                return true;
            }
            if (get && path.equals("/api/batteries")) {
                send(output, 200, json, Json.toJson(BaygoDashboard.batteries().toMap()));
                return true;
            }
            if (post && (path.equals("/api/batteries/select") || path.equals("/api/batteries/forget"))) {
                int number;
                try {
                    number = Integer.parseInt(String.valueOf(parameters.get("number")).trim());
                } catch (NumberFormatException e) {
                    sendError(output, 400, "battery number needed");
                    return true;
                }
                if (path.endsWith("select")) {
                    BaygoDashboard.batteries().select(number);
                    BaygoDashboard.log(number > 0 ? "battery " + number + " is in the robot" : "no battery chosen");
                } else {
                    BaygoDashboard.batteries().forget(number);
                    BaygoDashboard.log("battery " + number + ": runs forgotten");
                }
                send(output, 200, json, Json.toJson(BaygoDashboard.batteries().toMap()));
                return true;
            }
            if (get && path.equals("/api/precision")) {
                send(output, 200, json, Json.toJson(BaygoDashboard.precision().toMap()));
                return true;
            }
            if (post && path.equals("/api/precision/clear")) {
                BaygoDashboard.precision().clear();
                send(output, 200, json, "{\"ok\":true}");
                return true;
            }
            if (post && path.equals("/api/checklist/clear")) {
                BaygoDashboard.clearChecklist();
                send(output, 200, json, "{\"ok\":true}");
                return true;
            }
            if (get && path.equals("/api/profiles")) {
                Map<String, Object> reply = new LinkedHashMap<>();
                reply.put("profiles", tuning.profiles());
                send(output, 200, json, Json.toJson(reply));
                return true;
            }
            if (post && path.startsWith("/api/profiles/")) {
                String name = parameters.get("name");
                Map<String, Object> reply = new LinkedHashMap<>();
                switch (path) {
                    case "/api/profiles/save":
                        reply.put("saved", tuning.saveProfile(name));
                        BaygoDashboard.log("profile '" + name + "' saved");
                        break;
                    case "/api/profiles/load":
                        reply.put("loaded", tuning.loadProfile(name));
                        BaygoDashboard.log("profile '" + name + "' loaded");
                        break;
                    case "/api/profiles/delete":
                        reply.put("deleted", tuning.deleteProfile(name));
                        break;
                    default:
                        return false;
                }
                reply.put("profiles", tuning.profiles());
                send(output, 200, json, Json.toJson(reply));
                return true;
            }
            if (path.startsWith("/api/robot/")) {
                RobotLink link = BaygoDashboard.getRobotLink();
                if (link == null) {
                    sendError(output, 404, "only the laptop app talks to the robot");
                    return true;
                }
                String robot = parameters.get("robot");
                java.util.List<String> ids = new java.util.ArrayList<>();
                String idText = parameters.get("ids");
                if (idText != null && !idText.isEmpty()) {
                    ids.addAll(java.util.Arrays.asList(idText.split(",")));
                }
                if (get && path.equals("/api/robot/compare")) {
                    send(output, 200, json, Json.toJson(link.compare(robot)));
                    return true;
                }
                if (post && path.equals("/api/robot/push")) {
                    send(output, 200, json, Json.toJson(link.push(robot, ids, "true".equals(parameters.get("save")))));
                    return true;
                }
                if (post && path.equals("/api/robot/pull")) {
                    send(output, 200, json, Json.toJson(link.pull(robot, ids)));
                    return true;
                }
                return false;
            }
            if (path.startsWith("/api/practice")) {
                DashboardPractice practice = BaygoDashboard.getPractice();
                if (get && path.equals("/api/practice")) {
                    send(output, 200, json, "{\"available\":" + (practice != null)
                            + ",\"running\":" + (practice != null && practice.isRunning()) + "}");
                    return true;
                }
                if (practice == null) {
                    sendError(output, 404, "the practice simulator runs in the laptop app");
                    return true;
                }
                if (get && path.equals("/api/practice/challenges")) {
                    send(output, 200, json, practice.challengesJson());
                    return true;
                }
                if (post && path.equals("/api/practice/challenges/clear")) {
                    BaygoDashboard.challenges().clear(parameters.get("challenge"));
                    send(output, 200, json, practice.challengesJson());
                    return true;
                }
                switch (path) {
                    case "/api/practice/start":
                        practice.setDriverView("true".equals(parameters.get("driverView")));
                        practice.setDefense("true".equals(parameters.get("defense")));
                        practice.setChallenge(parameters.get("challenge"), parameters.get("driver"));
                        practice.start(parameters.get("alliance"));
                        break;
                    case "/api/practice/view":
                        practice.setDriverView("true".equals(parameters.get("driverView")));
                        break;
                    case "/api/practice/defense":
                        practice.setDefense("true".equals(parameters.get("on")));
                        break;
                    case "/api/practice/input":
                        practice.input(parameters.get("state"));
                        break;
                    case "/api/practice/stop":
                        practice.stop();
                        break;
                    default:
                        return false;
                }
                boolean running = practice.isRunning();
                send(output, 200, json, "{\"ok\":true,\"running\":" + running
                        + (running ? "" : ",\"result\":" + Json.toJson(practice.lastResult())) + "}");
                return true;
            }
            if (post && path.equals("/api/visualizer/route")) {
                PathVisualizer drawing = BaygoDashboard.getVisualizer();
                if (drawing == null) {
                    sendError(output, 404, "no Visualizer");
                    return true;
                }
                send(output, 200, json, drawing.route(
                        Double.parseDouble(parameters.get("fromX")), Double.parseDouble(parameters.get("fromY")),
                        Double.parseDouble(parameters.get("toX")), Double.parseDouble(parameters.get("toY")),
                        Double.parseDouble(parameters.get("deg"))));
                return true;
            }
        } catch (IOException | RuntimeException e) {
            sendError(output, 400, e.getMessage() == null ? e.getClass().getSimpleName() : e.getMessage());
            return true;
        }
        return false;
    }

    /**
     * Content type of the page's picture and brand files (/fields/name.webp, /brand/baymax-mark.svg,
     * /brand/alexandria.woff), or null for any other address.
     */
    static String fieldImageType(String path) {
        if (!path.matches("/fields/[a-z0-9_-]+\\.(webp|png|jpg|jpeg|svg)")
                && !path.matches("/brand/[a-z0-9_-]+\\.(svg|png|woff|woff2|txt)")) {
            return null;
        }
        if (path.endsWith(".webp")) {
            return "image/webp";
        }
        if (path.endsWith(".png")) {
            return "image/png";
        }
        if (path.endsWith(".svg")) {
            return "image/svg+xml";
        }
        if (path.endsWith(".woff")) {
            return "font/woff";
        }
        if (path.endsWith(".woff2")) {
            return "font/woff2";
        }
        if (path.endsWith(".txt")) {
            return "text/plain; charset=utf-8";
        }
        return "image/jpeg";
    }

    /** Answers 409 while an OpMode runs on the robot, so planning never takes CPU from the robot loop. */
    private boolean plannerMustWait(OutputStream output) throws IOException {
        if (BaygoDashboard.plannerWhileRunning || !"RUNNING".equals(data.opModeState())) {
            return false;
        }
        sendError(output, 409, "The planner waits while an OpMode is running, so it never slows the robot. "
                + "Stop the OpMode, or plan in the laptop app.");
        return true;
    }

    private String plannerJson() {
        DashboardPlanner planner = BaygoDashboard.getPlanner();
        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("available", planner != null);
        if (planner != null) {
            reply.put("options", planner.options());
            reply.put("defaults", planner.defaults());
        }
        return Json.toJson(reply);
    }

    private String stateJson() {
        Map<String, Object> state = new LinkedHashMap<>();
        state.put("name", "BAYGO Dashboard");
        state.put("library", com.baymax.baygo.Baygo.VERSION);
        state.put("team", com.baymax.baygo.Baygo.TEAM_NAME);
        state.put("teamNumber", com.baymax.baygo.Baygo.TEAM_NUMBER);
        state.put("opMode", data.opModeName());
        state.put("state", data.opModeState());
        Map<String, Object> tuningState = new LinkedHashMap<>();
        tuningState.put("version", tuning.getVersion());
        tuningState.put("storage", tuning.getStorage() == null ? "" : tuning.getStorage().getPath());
        tuningState.put("savedCount", tuning.savedIds().size());
        tuningState.put("items", tuning.toJsonList());
        tuningState.put("sections", BaygoDashboard.sections());
        state.put("tuning", tuningState);
        return Json.toJson(state);
    }

    // ---------------------------------------------------------------- live stream

    private void stream(Socket socket, OutputStream output) throws IOException {
        if (streams.incrementAndGet() > MAX_STREAMS) {
            streams.decrementAndGet();
            send(output, 503, "text/plain", "too many dashboards open");
            return;
        }
        try {
            socket.setSoTimeout(0);
            output.write(("HTTP/1.1 200 OK\r\n"
                    + "Content-Type: text/event-stream; charset=utf-8\r\n"
                    + "Cache-Control: no-store\r\n"
                    + "Connection: keep-alive\r\n"
                    + "Access-Control-Allow-Origin: *\r\n\r\n"
                    + "retry: 1000\n\n").getBytes(UTF8));
            output.flush();
            int sentData = -1;
            int sentTuning = tuning.getVersion();
            int sentLog = -1;
            long lastWrite = System.currentTimeMillis();
            while (running) {
                int dataVersion = data.getVersion();
                int tuningVersion = tuning.getVersion();
                long now = System.currentTimeMillis();
                if (dataVersion != sentData) {
                    int logVersion = data.getLogVersion();
                    String packet = data.telemetryJson(logVersion != sentLog);
                    output.write(("event: telemetry\ndata: " + packet + "\n\n").getBytes(UTF8));
                    sentData = dataVersion;
                    sentLog = logVersion;
                    lastWrite = now;
                }
                if (tuningVersion != sentTuning) {
                    output.write(("event: tuning\ndata: " + tuningVersion + "\n\n").getBytes(UTF8));
                    sentTuning = tuningVersion;
                    lastWrite = now;
                }
                if (now - lastWrite > PING_PERIOD_MS) {
                    output.write(": ping\n\n".getBytes(UTF8));
                    lastWrite = now;
                }
                output.flush();
                try {
                    Thread.sleep(STREAM_PERIOD_MS);
                } catch (InterruptedException e) {
                    return;
                }
            }
        } catch (SocketException ignored) {
            // dashboard closed
        } finally {
            streams.decrementAndGet();
        }
    }

    // ---------------------------------------------------------------- HTTP helpers

    private static String readHead(InputStream input) throws IOException {
        ByteArrayOutputStream head = new ByteArrayOutputStream();
        int matched = 0;
        while (head.size() < MAX_HEADER_BYTES) {
            int next = input.read();
            if (next < 0) {
                return head.size() == 0 ? null : new String(head.toByteArray(), LATIN1);
            }
            head.write(next);
            if ((matched == 0 || matched == 2) && next == '\r' || (matched == 1 || matched == 3) && next == '\n') {
                matched++;
                if (matched == 4) {
                    byte[] bytes = head.toByteArray();
                    return new String(bytes, 0, bytes.length - 4, LATIN1);
                }
            } else {
                matched = next == '\r' ? 1 : 0;
            }
        }
        return null;
    }

    private static byte[] readBody(InputStream input, int length) throws IOException {
        byte[] body = new byte[Math.max(0, length)];
        int offset = 0;
        while (offset < body.length) {
            int count = input.read(body, offset, body.length - offset);
            if (count < 0) {
                break;
            }
            offset += count;
        }
        return body;
    }

    private static void parseForm(String text, Map<String, String> into) throws UnsupportedEncodingException {
        for (String pair : text.split("&")) {
            if (pair.isEmpty()) {
                continue;
            }
            int equals = pair.indexOf('=');
            String key = equals >= 0 ? pair.substring(0, equals) : pair;
            String value = equals >= 0 ? pair.substring(equals + 1) : "";
            into.put(URLDecoder.decode(key, "UTF-8"), URLDecoder.decode(value, "UTF-8"));
        }
    }

    private void sendResource(OutputStream output, String name, String type) throws IOException {
        byte[] bytes;
        synchronized (resources) {
            bytes = resources.get(name);
            if (bytes == null) {
                bytes = loadResource(name);
                if (bytes != null) {
                    resources.put(name, bytes);
                }
            }
        }
        if (bytes == null) {
            send(output, 404, "text/plain", "missing dashboard file " + name);
            return;
        }
        send(output, 200, type, bytes);
    }

    private static byte[] loadResource(String name) throws IOException {
        InputStream stream = DashboardServer.class.getResourceAsStream("web/" + name);
        if (stream == null) {
            return null;
        }
        try {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[8192];
            int count;
            while ((count = stream.read(buffer)) > 0) {
                bytes.write(buffer, 0, count);
            }
            return bytes.toByteArray();
        } finally {
            stream.close();
        }
    }

    private static void sendError(OutputStream output, int status, String message) throws IOException {
        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("ok", false);
        reply.put("error", message == null ? "error" : message);
        send(output, status, "application/json; charset=utf-8", Json.toJson(reply));
    }

    private static void send(OutputStream output, int status, String type, String body) throws IOException {
        send(output, status, type, body.getBytes(UTF8));
    }

    private static void send(OutputStream output, int status, String type, byte[] body) throws IOException {
        String header = "HTTP/1.1 " + status + " " + reason(status) + "\r\n"
                + "Content-Type: " + type + "\r\n"
                + "Content-Length: " + body.length + "\r\n"
                + "Cache-Control: no-store\r\n"
                + "Access-Control-Allow-Origin: *\r\n"
                + "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                + "Connection: close\r\n\r\n";
        output.write(header.getBytes(LATIN1));
        output.write(body);
        output.flush();
    }

    private static String reason(int status) {
        switch (status) {
            case 200:
                return "OK";
            case 204:
                return "No Content";
            case 400:
                return "Bad Request";
            case 404:
                return "Not Found";
            case 405:
                return "Method Not Allowed";
            case 413:
                return "Payload Too Large";
            case 503:
                return "Service Unavailable";
            default:
                return "Error";
        }
    }

    /** A whole file (java.nio.file is not on the Control Hub's Android 7, so plain streams). */
    private static byte[] readFile(java.io.File file) throws IOException {
        try (InputStream input = new java.io.FileInputStream(file)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream((int) Math.max(256, Math.min(file.length(), 1 << 24)));
            byte[] buffer = new byte[8192];
            int read;
            while ((read = input.read(buffer)) > 0) {
                bytes.write(buffer, 0, read);
            }
            return bytes.toByteArray();
        }
    }
}
