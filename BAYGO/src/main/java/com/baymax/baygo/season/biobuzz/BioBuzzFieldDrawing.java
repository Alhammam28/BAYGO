package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.dashboard.FieldShape;

import java.util.ArrayList;
import java.util.List;

/**
 * The BIOBUZZ field for the dashboard: the season's official top-down field map, with the two
 * halves and the centre line (where the aim switches between NEAR and FAR) drawn over it.
 *
 * <p>The map is the BIOBUZZ Competition Manual's top view (Figure 9-17, AprilTag labels removed),
 * scaled so its inner walls are 0 and 144 in BAYGO field inches: origin at the audience corner by
 * the red ALLIANCE AREA, x toward blue, y away from the audience.
 */
public final class BioBuzzFieldDrawing {
    public static final String RED = "#ef4444";
    public static final String BLUE = "#3b82f6";
    /** Dashboard address of the field map (BAYGO/src/main/resources/.../dashboard/web/fields). */
    public static final String MAP = "/fields/biobuzz.webp";
    /** The map picture runs this far past the inner walls (walls and FLOWERS included). */
    public static final double MAP_MARGIN = 1.844;

    private BioBuzzFieldDrawing() {
    }

    public static List<FieldShape> create() {
        List<FieldShape> shapes = new ArrayList<>();
        double size = BioBuzz.FIELD_SIZE;
        double center = BioBuzz.CENTER;

        shapes.add(FieldShape.image(MAP, -MAP_MARGIN, -MAP_MARGIN, size + 2 * MAP_MARGIN, size + 2 * MAP_MARGIN));

        // The two halves: bottom (audience) aims at the NEAR CELL, top aims at FAR.
        shapes.add(FieldShape.rect(0, 0, size, center).fill("#F2C230").alpha(0.05));
        shapes.add(FieldShape.rect(0, center, size, size - center).fill("#38bdf8").alpha(0.05));
        shapes.add(FieldShape.line(0, center, size, center).stroke("#f8fafc").width(0.35).dashed().alpha(0.8));

        shapes.add(FieldShape.text(center, 4.5, "AUDIENCE").fill("#f8fafc").size(2.6).alpha(0.85));
        // 20 in apart so they also stay apart in the practice driver's view (field turned a quarter).
        shapes.add(FieldShape.text(size - 14, center - 10, "aim NEAR").fill("#fde68a").size(2.6));
        shapes.add(FieldShape.text(size - 14, center + 10, "aim FAR").fill("#bae6fd").size(2.6));
        return shapes;
    }
}
