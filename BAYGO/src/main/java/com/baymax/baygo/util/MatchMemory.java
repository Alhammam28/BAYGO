package com.baymax.baygo.util;

import com.baymax.baygo.geometry.Pose;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/** Carries information from autonomous into TeleOp. Static fields survive between OpModes. */
public final class MatchMemory {
    /** Pose at the end of autonomous, or null if nothing was saved. */
    public static volatile Pose pose;
    public static volatile Alliance alliance;
    private static final Map<String, Object> VALUES = new ConcurrentHashMap<>();

    private MatchMemory() {
    }

    public static void put(String key, Object value) {
        VALUES.put(key, value);
    }

    public static Object get(String key) {
        return VALUES.get(key);
    }

    public static void clear() {
        pose = null;
        alliance = null;
        VALUES.clear();
    }
}
