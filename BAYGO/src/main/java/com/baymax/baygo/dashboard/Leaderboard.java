package com.baymax.baygo.dashboard;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * The Practice tab's leaderboards: the best results of every driver challenge, kept on the
 * laptop in challenges.json next to the saved values. Each board keeps its top 10.
 */
public final class Leaderboard {
    /** Results kept per board. */
    public static final int KEEP = 10;
    private static final int MAX_NAME = 20;

    private final Map<String, Board> boards = new LinkedHashMap<>();
    private File file;
    private boolean loaded;

    private static final class Board {
        boolean lowerIsBetter;
        final List<Map<String, Object>> entries = new ArrayList<>();
    }

    public synchronized void setFile(File storage) {
        if (storage == null ? file == null : storage.equals(file)) {
            return;
        }
        file = storage;
        loaded = false;
        load();
    }

    /** "Ali" from anything a driver typed: no control characters, at most 20 characters, "Driver" when empty. */
    public static String cleanName(String name) {
        StringBuilder clean = new StringBuilder();
        if (name != null) {
            for (char c : name.trim().toCharArray()) {
                if (!Character.isISOControl(c) && clean.length() < MAX_NAME) {
                    clean.append(c);
                }
            }
        }
        String result = clean.toString().trim();
        return result.isEmpty() ? "Driver" : result;
    }

    /**
     * Adds a result to a challenge's board.
     *
     * @return its place, 1 = best, or 0 when it did not make the top 10
     */
    public synchronized int add(String challenge, boolean lowerIsBetter, String driver, double result, String alliance) {
        load();
        if (challenge == null || Double.isNaN(result) || Double.isInfinite(result)) {
            return 0;
        }
        Board board = boards.get(challenge);
        if (board == null) {
            board = new Board();
            boards.put(challenge, board);
        }
        board.lowerIsBetter = lowerIsBetter;
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("driver", cleanName(driver));
        entry.put("result", TestLog.round(result, 2));
        entry.put("alliance", alliance == null ? "" : alliance);
        entry.put("when", System.currentTimeMillis());
        board.entries.add(entry);
        sort(board);
        int place = board.entries.indexOf(entry) + 1;
        while (board.entries.size() > KEEP) {
            board.entries.remove(board.entries.size() - 1);
        }
        write();
        return place <= KEEP ? place : 0;
    }

    /** Best first; equal results keep the earlier one first. */
    private static void sort(final Board board) {
        Collections.sort(board.entries, new Comparator<Map<String, Object>>() {
            @Override
            public int compare(Map<String, Object> a, Map<String, Object> b) {
                int order = Double.compare(TestLog.number(a.get("result")), TestLog.number(b.get("result")));
                return board.lowerIsBetter ? order : -order;
            }
        });
    }

    /** A challenge's board, best first (copies). */
    public synchronized List<Map<String, Object>> board(String challenge) {
        load();
        List<Map<String, Object>> copy = new ArrayList<>();
        Board board = boards.get(challenge);
        if (board != null) {
            for (Map<String, Object> entry : board.entries) {
                copy.add(new LinkedHashMap<>(entry));
            }
        }
        return copy;
    }

    public synchronized void clear(String challenge) {
        load();
        if (boards.remove(challenge) != null) {
            write();
        }
    }

    // ---------------------------------------------------------------- file

    @SuppressWarnings("unchecked")
    private void load() {
        if (loaded) {
            return;
        }
        loaded = true;
        boards.clear();
        if (file == null || !file.isFile()) {
            return;
        }
        try (InputStream input = new FileInputStream(file)) {
            Object parsed = JsonReader.parse(new String(TestLog.readAll(input), StandardCharsets.UTF_8));
            if (!(parsed instanceof Map) || !(((Map<String, Object>) parsed).get("boards") instanceof Map)) {
                return;
            }
            Map<String, Object> saved = (Map<String, Object>) ((Map<String, Object>) parsed).get("boards");
            for (Map.Entry<String, Object> item : saved.entrySet()) {
                if (!(item.getValue() instanceof Map)) {
                    continue;
                }
                Map<String, Object> data = (Map<String, Object>) item.getValue();
                Board board = new Board();
                board.lowerIsBetter = Boolean.TRUE.equals(data.get("lowerIsBetter"));
                if (data.get("entries") instanceof List) {
                    for (Object entry : (List<Object>) data.get("entries")) {
                        if (entry instanceof Map) {
                            board.entries.add(new LinkedHashMap<>((Map<String, Object>) entry));
                        }
                    }
                }
                sort(board);
                boards.put(item.getKey(), board);
            }
        } catch (IOException | RuntimeException e) {
            boards.clear();
        }
    }

    private void write() {
        if (file == null) {
            return;
        }
        Map<String, Object> saved = new LinkedHashMap<>();
        for (Map.Entry<String, Board> item : boards.entrySet()) {
            Map<String, Object> data = new LinkedHashMap<>();
            data.put("lowerIsBetter", item.getValue().lowerIsBetter);
            data.put("entries", item.getValue().entries);
            saved.put(item.getKey(), data);
        }
        Map<String, Object> root = new LinkedHashMap<>();
        root.put("boards", saved);
        TestLog.writeJson(file, root);
    }
}
