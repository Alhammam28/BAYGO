package com.baymax.baygo.dashboard;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.StringReader;
import java.io.UnsupportedEncodingException;
import java.net.URLDecoder;
import java.net.URLEncoder;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The BAYGO match log format: small text files, one line per event, numbers only written when
 * they change.
 * <pre>
 * BAYGOLOG 1
 * m opMode BIOBUZZ%20Auto        metadata
 * k 3 robot/x                    key 3 is robot/x
 * f 1.24 3=45.2 4=19.9           frame at 1.24 s: changed numbers
 * s 1.24 7 NEAR                  text value of key 7 (URL-encoded)
 * p 1.24 10,9,20,15,...          the drawn path (x, y pairs)
 * l 1.24 volley%20done           a dashboard log line
 * </pre>
 */
public final class MatchLog {
    public static final String HEADER = "BAYGOLOG 1";

    private MatchLog() {
    }

    /** Turns values into log lines, remembering what was already written. */
    public static final class Writer {
        private final Map<String, Integer> keys = new LinkedHashMap<>();
        private final Map<Integer, Object> last = new LinkedHashMap<>();
        private String lastPath = "";

        public String header(Map<String, String> meta) {
            StringBuilder out = new StringBuilder(HEADER).append('\n');
            for (Map.Entry<String, String> entry : meta.entrySet()) {
                out.append("m ").append(entry.getKey()).append(' ').append(encode(entry.getValue())).append('\n');
            }
            return out.toString();
        }

        /** Lines for one moment: new keys, changed numbers and changed text. */
        public String frame(double time, Map<String, Object> values) {
            StringBuilder definitions = new StringBuilder();
            StringBuilder numbers = new StringBuilder();
            StringBuilder texts = new StringBuilder();
            String stamp = number(time);
            for (Map.Entry<String, Object> entry : values.entrySet()) {
                Integer index = keys.get(entry.getKey());
                if (index == null) {
                    index = keys.size();
                    keys.put(entry.getKey(), index);
                    definitions.append("k ").append(index).append(' ').append(entry.getKey()).append('\n');
                }
                Object value = entry.getValue();
                if (value instanceof Boolean) {
                    value = ((Boolean) value) ? 1.0 : 0.0;
                }
                Object previous = last.get(index);
                if (value instanceof Number) {
                    double number = ((Number) value).doubleValue();
                    if (Double.isNaN(number) || Double.isInfinite(number)) {
                        continue;
                    }
                    String text = number(number);
                    if (!text.equals(previous)) {
                        last.put(index, text);
                        numbers.append(' ').append(index).append('=').append(text);
                    }
                } else {
                    String text = String.valueOf(value);
                    if (!text.equals(previous)) {
                        last.put(index, text);
                        texts.append("s ").append(stamp).append(' ').append(index).append(' ').append(encode(text)).append('\n');
                    }
                }
            }
            StringBuilder out = new StringBuilder(definitions);
            if (numbers.length() > 0) {
                out.append("f ").append(stamp).append(numbers).append('\n');
            }
            out.append(texts);
            return out.toString();
        }

        /** The drawn path, only when it changed. */
        public String path(double time, double[] points) {
            StringBuilder text = new StringBuilder();
            for (int i = 0; i < points.length; i++) {
                if (i > 0) {
                    text.append(',');
                }
                text.append(number(points[i]));
            }
            String joined = text.toString();
            if (joined.equals(lastPath)) {
                return "";
            }
            lastPath = joined;
            return "p " + number(time) + ' ' + joined + '\n';
        }

        public String logLine(double time, String line) {
            return "l " + number(time) + ' ' + encode(line) + '\n';
        }
    }

    /** A whole log read back: numbers per key over time, text values, paths and log lines. */
    public static final class Recording {
        public final Map<String, String> meta = new LinkedHashMap<>();
        public final Map<String, List<double[]>> series = new LinkedHashMap<>();
        public final Map<String, List<Object[]>> texts = new LinkedHashMap<>();
        public final List<Object[]> paths = new ArrayList<>();
        public final List<Object[]> lines = new ArrayList<>();
        public double duration;

        /** Value of a numeric key at a time (the last one written before it), NaN when unknown. */
        public double valueAt(String key, double time) {
            List<double[]> samples = series.get(key);
            if (samples == null || samples.isEmpty() || samples.get(0)[0] > time) {
                return Double.NaN;
            }
            int low = 0;
            int high = samples.size() - 1;
            while (low < high) {
                int middle = (low + high + 1) >> 1;
                if (samples.get(middle)[0] <= time) {
                    low = middle;
                } else {
                    high = middle - 1;
                }
            }
            return samples.get(low)[1];
        }
    }

    public static Recording read(String text) throws IOException {
        Recording recording = new Recording();
        BufferedReader reader = new BufferedReader(new StringReader(text));
        String header = reader.readLine();
        if (header == null || !header.startsWith("BAYGOLOG")) {
            throw new IOException("not a BAYGO log");
        }
        Map<Integer, String> keys = new LinkedHashMap<>();
        String line;
        while ((line = reader.readLine()) != null) {
            if (line.length() < 3) {
                continue;
            }
            String[] parts = line.split(" ", 4);
            switch (line.charAt(0)) {
                case 'm':
                    recording.meta.put(parts[1], parts.length > 2 ? decode(parts[2]) : "");
                    break;
                case 'k':
                    keys.put(Integer.parseInt(parts[1]), line.substring(line.indexOf(' ', 2) + 1));
                    break;
                case 'f': {
                    String[] items = line.split(" ");
                    double time = Double.parseDouble(items[1]);
                    recording.duration = Math.max(recording.duration, time);
                    for (int i = 2; i < items.length; i++) {
                        int equals = items[i].indexOf('=');
                        String key = keys.get(Integer.parseInt(items[i].substring(0, equals)));
                        List<double[]> samples = recording.series.get(key);
                        if (samples == null) {
                            samples = new ArrayList<>();
                            recording.series.put(key, samples);
                        }
                        samples.add(new double[] {time, Double.parseDouble(items[i].substring(equals + 1))});
                    }
                    break;
                }
                case 's': {
                    double time = Double.parseDouble(parts[1]);
                    String key = keys.get(Integer.parseInt(parts[2]));
                    List<Object[]> values = recording.texts.get(key);
                    if (values == null) {
                        values = new ArrayList<>();
                        recording.texts.put(key, values);
                    }
                    values.add(new Object[] {time, parts.length > 3 ? decode(parts[3]) : ""});
                    break;
                }
                case 'p': {
                    String[] numbers = parts.length > 2 ? parts[2].split(",") : new String[0];
                    double[] points = new double[numbers.length];
                    for (int i = 0; i < numbers.length; i++) {
                        points[i] = Double.parseDouble(numbers[i]);
                    }
                    recording.paths.add(new Object[] {Double.parseDouble(parts[1]), points});
                    break;
                }
                case 'l':
                    recording.lines.add(new Object[] {Double.parseDouble(parts[1]), parts.length > 2 ? decode(parts[2]) : ""});
                    break;
                default:
                    break;
            }
        }
        return recording;
    }

    static String number(double value) {
        if (value == Math.rint(value) && Math.abs(value) < 1e15) {
            return String.valueOf((long) value);
        }
        String text = String.format(Locale.US, "%.4f", value);
        int end = text.length();
        while (text.charAt(end - 1) == '0') {
            end--;
        }
        if (text.charAt(end - 1) == '.') {
            end--;
        }
        return text.substring(0, end);
    }

    static String encode(String text) {
        try {
            return URLEncoder.encode(text, "UTF-8").replace("+", "%20");
        } catch (UnsupportedEncodingException e) {
            return text;
        }
    }

    static String decode(String text) {
        try {
            return URLDecoder.decode(text, "UTF-8");
        } catch (UnsupportedEncodingException | IllegalArgumentException e) {
            return text;
        }
    }
}
