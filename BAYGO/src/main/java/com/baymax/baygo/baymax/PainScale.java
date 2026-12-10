package com.baymax.baygo.baymax;

/**
 * BAYMAX's pain scale: "On a scale of 1 to 10, how would you rate your pain?" Here the robot
 * answers for itself, from what BAYMAX found wrong with it. 0 = healthy, 10 = it cannot play.
 */
public final class PainScale {
    public static final int NONE = 0;
    public static final int MAX = 10;

    private PainScale() {
    }

    public static int clamp(int pain) {
        return Math.max(NONE, Math.min(MAX, pain));
    }

    /** A few words for a pain level: "no pain", "a little sore" ... "worst pain". */
    public static String describe(int pain) {
        int level = clamp(pain);
        if (level == 0) {
            return "no pain";
        }
        if (level <= 2) {
            return "a little sore";
        }
        if (level <= 4) {
            return "it hurts";
        }
        if (level <= 6) {
            return "hurts a lot";
        }
        if (level <= 8) {
            return "badly hurt";
        }
        return "worst pain";
    }

    /** "[###-------]" for the Driver Station. */
    public static String bar(int pain) {
        int level = clamp(pain);
        StringBuilder bar = new StringBuilder(MAX + 2);
        bar.append('[');
        for (int i = 1; i <= MAX; i++) {
            bar.append(i <= level ? '#' : '-');
        }
        return bar.append(']').toString();
    }

    /** Green when healthy, yellow when it hurts, red when badly hurt (for drawings). */
    public static String color(int pain) {
        int level = clamp(pain);
        return level <= 2 ? "#22c55e" : level <= 6 ? "#F2C230" : "#ef4444";
    }
}
