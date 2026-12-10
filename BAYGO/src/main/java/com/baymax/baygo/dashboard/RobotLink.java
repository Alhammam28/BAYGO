package com.baymax.baygo.dashboard;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.net.URLEncoder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The laptop app talking to the robot's dashboard: compare tuning values, send the laptop's
 * values to the robot (and save them there), or fetch the robot's values.
 */
public final class RobotLink {
    /** Control Hub, then a phone Robot Controller. */
    public static final List<String> ROBOTS = Arrays.asList("http://192.168.43.1:8099", "http://192.168.49.1:8099");

    private final TuningRegistry tuning;
    public int timeoutMillis = 1500;

    public RobotLink(TuningRegistry tuning) {
        this.tuning = tuning;
    }

    /** Only the robot addresses (and this computer, for tests) can be reached. */
    public static boolean allowed(String base) {
        return base != null && (ROBOTS.contains(base) || base.matches("http://(127\\.0\\.0\\.1|localhost):\\d{2,5}"));
    }

    /** The robot's values, id -> text. */
    @SuppressWarnings("unchecked")
    public Map<String, String> robotValues(String base) throws IOException {
        check(base);
        Map<String, Object> state = JsonReader.parseObject(request(base + "/api/state", null));
        Map<String, Object> info = (Map<String, Object>) state.get("tuning");
        Map<String, String> values = new LinkedHashMap<>();
        for (Object item : (List<Object>) info.get("items")) {
            Map<String, Object> map = (Map<String, Object>) item;
            values.put(String.valueOf(map.get("id")), String.valueOf(map.get("value")));
        }
        return values;
    }

    /** What differs: {robot, differences: [{id, laptop, robot}], onlyLaptop: [...], onlyRobot: [...]}. */
    public Map<String, Object> compare(String base) throws IOException {
        Map<String, String> robot = robotValues(base);
        Map<String, String> laptop = tuning.valuesById();
        List<Object> differences = new ArrayList<>();
        List<String> onlyLaptop = new ArrayList<>();
        for (Map.Entry<String, String> entry : laptop.entrySet()) {
            String robotValue = robot.get(entry.getKey());
            if (robotValue == null) {
                onlyLaptop.add(entry.getKey());
            } else if (!robotValue.equals(entry.getValue())) {
                Map<String, Object> difference = new LinkedHashMap<>();
                difference.put("id", entry.getKey());
                difference.put("laptop", entry.getValue());
                difference.put("robot", robotValue);
                differences.add(difference);
            }
        }
        List<String> onlyRobot = new ArrayList<>();
        for (String id : robot.keySet()) {
            if (!laptop.containsKey(id)) {
                onlyRobot.add(id);
            }
        }
        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("robot", base);
        reply.put("differences", differences);
        reply.put("onlyLaptop", onlyLaptop);
        reply.put("onlyRobot", onlyRobot);
        return reply;
    }

    /** Sends the laptop's values of {@code ids} to the robot; saves them there when asked. */
    public Map<String, Object> push(String base, List<String> ids, boolean save) throws IOException {
        check(base);
        Map<String, String> laptop = tuning.valuesById();
        List<String> sent = new ArrayList<>();
        List<String> failed = new ArrayList<>();
        for (String id : ids) {
            String value = laptop.get(id);
            if (value == null) {
                failed.add(id + ": not on the laptop");
                continue;
            }
            try {
                request(base + "/api/set", "id=" + encode(id) + "&value=" + encode(value));
                sent.add(id);
            } catch (IOException e) {
                failed.add(id + ": " + e.getMessage());
            }
        }
        if (save && !sent.isEmpty()) {
            request(base + "/api/save", "");
        }
        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("sent", sent);
        reply.put("failed", failed);
        reply.put("saved", save && !sent.isEmpty());
        return reply;
    }

    /** Copies the robot's values of {@code ids} onto the laptop. */
    public Map<String, Object> pull(String base, List<String> ids) throws IOException {
        Map<String, String> robot = robotValues(base);
        List<String> copied = new ArrayList<>();
        List<String> failed = new ArrayList<>();
        for (String id : ids) {
            String value = robot.get(id);
            try {
                if (value == null) {
                    throw new IllegalArgumentException("not on the robot");
                }
                tuning.set(id, value);
                copied.add(id);
            } catch (IllegalArgumentException e) {
                failed.add(id + ": " + e.getMessage());
            }
        }
        Map<String, Object> reply = new LinkedHashMap<>();
        reply.put("copied", copied);
        reply.put("failed", failed);
        return reply;
    }

    private static void check(String base) throws IOException {
        if (!allowed(base)) {
            throw new IOException("not a robot address: " + base);
        }
    }

    private String request(String address, String form) throws IOException {
        HttpURLConnection connection = (HttpURLConnection) new URL(address).openConnection();
        connection.setConnectTimeout(timeoutMillis);
        connection.setReadTimeout(timeoutMillis * 4);
        if (form != null) {
            byte[] body = form.getBytes(StandardCharsets.UTF_8);
            connection.setDoOutput(true);
            connection.setRequestMethod("POST");
            connection.setRequestProperty("Content-Type", "application/x-www-form-urlencoded");
            connection.setFixedLengthStreamingMode(body.length);
            try (OutputStream output = connection.getOutputStream()) {
                output.write(body);
            }
        }
        int status = connection.getResponseCode();
        InputStream stream = status >= 400 ? connection.getErrorStream() : connection.getInputStream();
        String text = "";
        if (stream != null) {
            try (InputStream input = stream) {
                ByteArrayOutputStream bytes = new ByteArrayOutputStream();
                byte[] buffer = new byte[8192];
                int count;
                while ((count = input.read(buffer)) > 0) {
                    bytes.write(buffer, 0, count);
                }
                text = new String(bytes.toByteArray(), StandardCharsets.UTF_8);
            }
        }
        if (status >= 400) {
            throw new IOException("robot answered " + status + " " + text);
        }
        return text;
    }

    private static String encode(String text) throws IOException {
        return URLEncoder.encode(text, "UTF-8");
    }
}
