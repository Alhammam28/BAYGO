package com.baymax.baygo.dashboard;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The black box: while an OpMode runs, every dashboard value is written to a match log 25 times a
 * second (with the drawn path and the log lines). Replay them in the dashboard's Logs tab.
 */
public final class MatchRecorder {
    public static final String EXTENSION = ".baygolog";
    /** Seconds between frames. */
    public static double period = 0.04;
    /** Logs kept in the folder; older ones are deleted. */
    public static int keep = 40;
    /** Largest log, bytes (about 40 minutes of a busy OpMode). */
    public static long maxBytes = 25L * 1024 * 1024;
    public static boolean enabled = true;

    private static File folder;
    private static Thread thread;
    private static volatile boolean running;
    private static volatile File current;

    private MatchRecorder() {
    }

    /** Where logs go (BaygoDashboard sets it next to the tuning file). */
    public static synchronized void setFolder(File logFolder) {
        folder = logFolder;
    }

    public static synchronized File getFolder() {
        return folder;
    }

    public static File currentFile() {
        return current;
    }

    static synchronized void start(final DashboardData data, String opMode) {
        stop();
        if (!enabled || folder == null) {
            return;
        }
        if (!folder.isDirectory() && !folder.mkdirs()) {
            return;
        }
        String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
        final File file = new File(folder, stamp + "_" + opMode.replaceAll("[^A-Za-z0-9]+", "-") + EXTENSION);
        final Map<String, String> meta = new LinkedHashMap<>();
        meta.put("opMode", opMode);
        meta.put("started", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(new Date()));
        running = true;
        current = file;
        thread = new Thread(new Runnable() {
            @Override
            public void run() {
                record(data, file, meta);
            }
        }, "BAYGO match recorder");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
        prune();
    }

    static synchronized void stop() {
        running = false;
        if (thread != null) {
            try {
                thread.join(1000);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            thread = null;
        }
        current = null;
    }

    private static void record(DashboardData data, File file, Map<String, String> meta) {
        MatchLog.Writer writer = new MatchLog.Writer();
        long start = System.nanoTime();
        int logVersion = data.getLogVersion();
        long written = 0;
        try (Writer out = new OutputStreamWriter(new FileOutputStream(file), StandardCharsets.UTF_8)) {
            out.write(writer.header(meta));
            while (running && written < maxBytes) {
                double time = (System.nanoTime() - start) * 1e-9;
                StringBuilder chunk = new StringBuilder(writer.frame(time, data.snapshotValues()));
                List<FieldShape> path = data.layerCopy("path");
                if (path != null && !path.isEmpty()) {
                    Object points = path.get(0).data.get("pts");
                    if (points instanceof double[]) {
                        chunk.append(writer.path(time, (double[]) points));
                    }
                }
                for (String line : data.logSince(logVersion)) {
                    chunk.append(writer.logLine(time, line.trim()));
                }
                logVersion = data.getLogVersion();
                out.write(chunk.toString());
                written += chunk.length();
                out.flush();
                Thread.sleep((long) (period * 1000));
            }
        } catch (IOException e) {
            data.log("match log stopped: " + e.getMessage());
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    /** Logs in the folder, newest first. */
    public static synchronized List<File> list() {
        List<File> files = new ArrayList<>();
        if (folder == null || !folder.isDirectory()) {
            return files;
        }
        File[] found = folder.listFiles();
        if (found != null) {
            for (File file : found) {
                if (file.getName().endsWith(EXTENSION)) {
                    files.add(file);
                }
            }
        }
        files.sort(new Comparator<File>() {
            @Override
            public int compare(File a, File b) {
                return b.getName().compareTo(a.getName());
            }
        });
        return files;
    }

    /** A log by name, or null (only plain names inside the log folder). */
    public static synchronized File find(String name) {
        if (name == null || !name.matches("[A-Za-z0-9_.-]+") || !name.endsWith(EXTENSION) || folder == null) {
            return null;
        }
        File file = new File(folder, name);
        return file.isFile() ? file : null;
    }

    private static void prune() {
        List<File> files = list();
        for (int i = Math.max(1, keep); i < files.size(); i++) {
            if (!files.get(i).equals(current)) {
                //noinspection ResultOfMethodCallIgnored
                files.get(i).delete();
            }
        }
    }

    static List<Object> describe(List<File> files) {
        List<Object> list = new ArrayList<>();
        for (File file : files) {
            Map<String, Object> item = new LinkedHashMap<>();
            item.put("name", file.getName());
            item.put("size", file.length());
            item.put("modified", file.lastModified());
            item.put("recording", file.equals(current));
            list.add(item);
        }
        return list;
    }
}
