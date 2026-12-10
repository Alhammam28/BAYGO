package com.baymax.baygo.vision;

import com.baymax.baygo.geometry.Pose;

import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * Which CELL of each HIVE is up, from tag heights. When both CELLS of a HIVE are seen, the higher
 * one is up (no geometry needed); with one CELL, its height is compared with the layout's split
 * height. A state only changes after it has been seen for {@link #confirmSeconds}.
 */
public class HiveStateDetector {
    /** How long a new state must be seen before it counts, seconds. */
    public double confirmSeconds = 0.3;

    private final TagLayout layout;
    private final CameraMount camera;
    private final Map<TagLayout.Cell, Boolean> state = new EnumMap<>(TagLayout.Cell.class);
    private final Map<TagLayout.Cell, Boolean> candidate = new EnumMap<>(TagLayout.Cell.class);
    private final Map<TagLayout.Cell, Double> candidateSince = new EnumMap<>(TagLayout.Cell.class);

    public HiveStateDetector(TagLayout layout, CameraMount camera) {
        this.layout = layout;
        this.camera = camera;
    }

    /** Looks at this loop's tags; robot is the current pose estimate. */
    public void update(Pose robot, List<TagObservation> tags, double time) {
        Map<TagLayout.Cell, double[]> heights = new EnumMap<>(TagLayout.Cell.class);
        for (TagObservation tag : tags) {
            TagLayout.Cell cell = TagLayout.Cell.of(tag.id);
            if (cell == null) {
                continue;
            }
            double[] seen = camera.toRobot(tag.x, tag.y, tag.z);
            double[] sum = heights.get(cell);
            if (sum == null) {
                sum = new double[2];
                heights.put(cell, sum);
            }
            sum[0] += seen[2];
            sum[1]++;
        }
        for (boolean red : new boolean[] {true, false}) {
            TagLayout.Cell near = red ? TagLayout.Cell.RED_NEAR : TagLayout.Cell.BLUE_NEAR;
            TagLayout.Cell far = red ? TagLayout.Cell.RED_FAR : TagLayout.Cell.BLUE_FAR;
            double[] nearHeight = heights.get(near);
            double[] farHeight = heights.get(far);
            Boolean nearUp = null;
            if (nearHeight != null && farHeight != null) {
                nearUp = nearHeight[0] / nearHeight[1] > farHeight[0] / farHeight[1];
            } else if (nearHeight != null) {
                nearUp = nearHeight[0] / nearHeight[1] > layout.splitHeight();
            } else if (farHeight != null) {
                nearUp = farHeight[0] / farHeight[1] <= layout.splitHeight();
            }
            if (nearUp != null) {
                vote(near, nearUp, time);
                vote(far, !nearUp, time);
            }
        }
    }

    private void vote(TagLayout.Cell cell, boolean up, double time) {
        Boolean known = state.get(cell);
        if (known != null && known == up) {
            candidate.remove(cell);
            return;
        }
        Boolean waiting = candidate.get(cell);
        if (waiting == null || waiting != up) {
            candidate.put(cell, up);
            candidateSince.put(cell, time);
        } else if (time - candidateSince.get(cell) >= confirmSeconds) {
            state.put(cell, up);
            candidate.remove(cell);
        }
    }

    /** Is the CELL up: true, false, or null when it has not been seen yet. */
    public Boolean isUp(TagLayout.Cell cell) {
        return state.get(cell);
    }
}
