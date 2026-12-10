package com.baymax.baygo.vision;

import com.baymax.baygo.dashboard.Tune;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Where the BIOBUZZ AprilTags are (Competition Manual 9.9): clusters of four 3.25 in tags under
 * each CELL, facing down at the TILES. The CELLS swing with their HIVE (30 degrees), so a tag sits
 * higher when its CELL is up: that is how {@link HiveStateDetector} sees which CELL is up.
 *
 * <p>Field inches, BAYGO coordinates (origin at the audience corner by the red ALLIANCE AREA). The
 * cell geometry is an estimate from the manual drawings; measure it once with
 * {@link #fitArmAndDrop} (the Tag Calibration OpMode does it) for the best accuracy.
 */
public class TagLayout {
    /** Horizontal distance from the HIVE pivot to a cluster centre with the HIVE level, inches. */
    @Tune(min = 5, max = 35, step = 0.25, help = "HIVE pivot to tag cluster, along the HIVE (level HIVE)")
    public double clusterArm = 18.6;
    /** How far the cluster is below the pivot with the HIVE level, inches (positive = below). */
    @Tune(min = -10, max = 30, step = 0.25, help = "Tag cluster below the HIVE pivot (level HIVE)")
    public double clusterDrop = 9;
    @Tune(min = 30, max = 60, step = 0.25, help = "Height of the HIVE pivot")
    public double pivotHeight = 43.95;
    @Tune(min = 0, max = 45, step = 0.5, degrees = true, help = "HIVE tilt when it rests on one side")
    public double tilt = Math.toRadians(30);
    /** Red HIVE pivot x; blue is mirrored. */
    public double redPivotX = 72 - 25.5 / 2;
    public double pivotY = 72;
    /** Tag centres across a cluster, from left to right seen from above, inches. */
    public double[] tagOffsets = {-6.5, -2.75, 2.75, 6.5};

    public enum Cell {
        RED_NEAR(34, 35, 36, 37),
        RED_FAR(33, 32, 31, 30),
        BLUE_NEAR(38, 39, 40, 41),
        BLUE_FAR(45, 44, 43, 42);

        /** Tag ids from left to right seen from above (Figure 9-17). */
        public final int[] ids;

        Cell(int... ids) {
            this.ids = ids;
        }

        public boolean isRed() {
            return this == RED_NEAR || this == RED_FAR;
        }

        /** NEAR is the audience side (smaller y). */
        public boolean isNear() {
            return this == RED_NEAR || this == BLUE_NEAR;
        }

        public static Cell of(int id) {
            for (Cell cell : values()) {
                for (int tag : cell.ids) {
                    if (tag == id) {
                        return cell;
                    }
                }
            }
            return null;
        }
    }

    /** One tag in one HIVE state. */
    public static final class TagPlace {
        public final int id;
        public final Cell cell;
        public final double x;
        public final double y;
        public final double z;

        TagPlace(int id, Cell cell, double x, double y, double z) {
            this.id = id;
            this.cell = cell;
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    /** True for BIOBUZZ CELL tags (30 to 45). */
    public boolean isKnown(int id) {
        return Cell.of(id) != null;
    }

    public double pivotX(Cell cell) {
        return cell.isRed() ? redPivotX : 144 - redPivotX;
    }

    /** The tag's place when its CELL is up (or down). */
    public TagPlace place(int id, boolean cellUp) {
        Cell cell = Cell.of(id);
        if (cell == null) {
            return null;
        }
        int index = 0;
        for (int i = 0; i < cell.ids.length; i++) {
            if (cell.ids[i] == id) {
                index = i;
            }
        }
        double side = cell.isNear() ? -1 : 1;
        // Level HIVE: cluster at (side * arm, -drop) from the pivot. Tilting raises this side when up.
        double angle = cellUp ? tilt : -tilt;
        double along = clusterArm * Math.cos(angle) + clusterDrop * Math.sin(angle);
        double height = pivotHeight + clusterArm * Math.sin(angle) - clusterDrop * Math.cos(angle);
        double x = pivotX(cell) + tagOffsets[index];
        double y = pivotY + side * along;
        return new TagPlace(id, cell, x, y, height);
    }

    /** Height halfway between a cluster's up and down positions: above it the CELL is up. */
    public double splitHeight() {
        return pivotHeight - clusterDrop * Math.cos(tilt);
    }

    /**
     * Measures {@link #clusterArm} and {@link #clusterDrop} from tags seen from a known robot pose:
     * each entry is {horizontal distance of the tag from the pivot along the HIVE, tag height,
     * 1 if its CELL was up else 0}. Least squares on along = a cos t +- d sin t, height = p +- a sin t - d cos t.
     * Returns {arm, drop} or null when there is too little.
     */
    public double[] fitArmAndDrop(List<double[]> seen) {
        if (seen.size() < 2) {
            return null;
        }
        double c = Math.cos(tilt);
        double s = Math.sin(tilt);
        double saa = 0;
        double sad = 0;
        double sdd = 0;
        double sar = 0;
        double sdr = 0;
        for (double[] item : seen) {
            double sign = item[2] > 0.5 ? 1 : -1;
            // along: [c, sign*s] . [a, d] = along
            double[][] rows = {{c, sign * s, item[0]}, {sign * s, -c, item[1] - pivotHeight}};
            for (double[] row : rows) {
                saa += row[0] * row[0];
                sad += row[0] * row[1];
                sdd += row[1] * row[1];
                sar += row[0] * row[2];
                sdr += row[1] * row[2];
            }
        }
        double determinant = saa * sdd - sad * sad;
        if (Math.abs(determinant) < 1e-9) {
            return null;
        }
        return new double[] {(sar * sdd - sad * sdr) / determinant, (saa * sdr - sad * sar) / determinant};
    }

    /** Every tag in both states, for drawing. */
    public Map<Integer, TagPlace[]> all() {
        Map<Integer, TagPlace[]> places = new LinkedHashMap<>();
        for (Cell cell : Cell.values()) {
            for (int id : cell.ids) {
                places.put(id, new TagPlace[] {place(id, true), place(id, false)});
            }
        }
        return places;
    }
}
