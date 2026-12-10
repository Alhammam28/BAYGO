package com.baymax.baygo.vision;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;

import java.util.List;

/**
 * Corrects the odometry with AprilTags. Each tag gives a robot position (the heading comes from
 * the Pinpoint IMU, which drifts very little); far, weak or unlikely sightings are ignored and the
 * rest pull the pose a little at a time, so one bad frame cannot throw the robot off.
 */
public class TagRelocalizer {
    /** The tunable part, kept in BaygoConfig so the dashboard can change it live. */
    public static class Settings {
        @Tune(min = 10, max = 200, step = 5, help = "Ignore tags farther than this")
        public double maxRange = 90;
        @Tune(min = 0, max = 200, step = 1, help = "Ignore detections with a lower decision margin")
        public double minMargin = 20;
        @Tune(min = 1, max = 48, step = 1, help = "Ignore fixes farther than this from the odometry")
        public double maxJump = 18;
        @Tune(min = 0, max = 1, step = 0.05, help = "How much of each fix is applied (0 = off)")
        public double gain = 0.3;
        @Tune(min = 0, max = 2, step = 0.05, help = "Least seconds between corrections")
        public double minInterval = 0.1;

        void applyTo(TagRelocalizer relocalizer) {
            relocalizer.settings = this;
        }
    }

    private Settings settings = new Settings();

    private final TagLayout layout;
    private final CameraMount camera;
    private final HiveStateDetector hive;
    private double lastCorrection = Double.NEGATIVE_INFINITY;
    private double[] lastFix;
    private int used;

    public TagRelocalizer(TagLayout layout, CameraMount camera, HiveStateDetector hive) {
        this.layout = layout;
        this.camera = camera;
        this.hive = hive;
    }

    /** Where the tags put the robot {x, y, tags used}, or null; heading is the odometry's. */
    public double[] fix(Pose odometry, List<TagObservation> tags) {
        double sumX = 0;
        double sumY = 0;
        double weights = 0;
        int count = 0;
        for (TagObservation tag : tags) {
            if (!layout.isKnown(tag.id) || tag.range() > settings.maxRange || tag.margin < settings.minMargin) {
                continue;
            }
            double[] seen = camera.toRobot(tag.x, tag.y, tag.z);
            Boolean up = hive.isUp(TagLayout.Cell.of(tag.id));
            // Unknown state: the height says which place fits.
            boolean cellUp = up != null ? up : seen[2] > layout.splitHeight();
            TagLayout.TagPlace place = layout.place(tag.id, cellUp);
            double cos = Math.cos(odometry.heading);
            double sin = Math.sin(odometry.heading);
            double x = place.x - (seen[0] * cos - seen[1] * sin);
            double y = place.y - (seen[0] * sin + seen[1] * cos);
            double weight = 1 / Math.max(1, tag.range() * tag.range() / 400);
            sumX += x * weight;
            sumY += y * weight;
            weights += weight;
            count++;
        }
        if (count == 0) {
            return null;
        }
        return new double[] {sumX / weights, sumY / weights, count};
    }

    /**
     * The odometry pose moved toward the tag fix, or null when nothing should change. Fixes that
     * jump too far are only trusted after the same fix shows up twice in a row.
     */
    public Pose correct(Pose odometry, List<TagObservation> tags, double time) {
        if (settings.gain <= 0 || time - lastCorrection < settings.minInterval) {
            return null;
        }
        double[] fix = fix(odometry, tags);
        if (fix == null) {
            return null;
        }
        double jump = Math.hypot(fix[0] - odometry.x, fix[1] - odometry.y);
        if (jump > settings.maxJump) {
            boolean repeated = lastFix != null && Math.hypot(fix[0] - lastFix[0], fix[1] - lastFix[1]) < 2;
            lastFix = fix;
            if (!repeated) {
                return null;
            }
        }
        lastFix = fix;
        lastCorrection = time;
        used++;
        double share = jump > settings.maxJump ? 1 : MathUtil.clamp(settings.gain, 0, 1);
        return new Pose(odometry.x + (fix[0] - odometry.x) * share, odometry.y + (fix[1] - odometry.y) * share, odometry.heading);
    }

    public int getCorrections() {
        return used;
    }
}
