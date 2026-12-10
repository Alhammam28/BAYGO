package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.dashboard.PathVisualizer;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.util.Alliance;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * BIOBUZZ for the path Visualizer: warns when the 18 in robot (real heading) hits the HIVE frame
 * or a wall, or crosses to the other alliance's side in AUTO (G402), and offers the starts,
 * shooting spots, pickups and PARK slots to snap to.
 */
public final class BioBuzzFieldRules implements PathVisualizer.FieldRules {
    private final DriverControls controls;
    private final AutoTiming timing;

    /** @param controls the team's shooting spot settings (shot distance and sideways), may be null */
    public BioBuzzFieldRules(DriverControls controls) {
        this(controls, new AutoTiming());
    }

    /** @param timing the team's auto timing (how long a volley takes in the simulation) */
    public BioBuzzFieldRules(DriverControls controls, AutoTiming timing) {
        this.controls = controls;
        this.timing = timing == null ? new AutoTiming() : timing;
    }

    @Override
    public List<double[]> obstacles() {
        List<double[]> boxes = new ArrayList<>();
        boxes.add(new double[] {BioBuzz.CENTER, BioBuzz.CENTER, BioBuzz.FRAME_HALF_X, BioBuzz.FRAME_HALF_Y});
        return boxes;
    }

    @Override
    public double actionSeconds(String kind, double requested) {
        switch (kind) {
            case "SHOOT":
                return Math.min(timing.readyTimeout, timing.plannerReadySeconds) + timing.feedSeconds;
            case "PICKUP":
            case "WAIT":
            case "WAIT_UNTIL":
                return requested;
            default:
                return 0;
        }
    }

    @Override
    public String autoJava(com.baymax.baygo.paths.PathSketch sketch, String alliance, double simulatedSeconds) {
        return BioBuzzAutoExport.toJava(sketch, alliance, simulatedSeconds);
    }

    @Override
    public List<PathVisualizer.Problem> check(List<double[]> samples, String alliance) {
        Alliance side = "BLUE".equalsIgnoreCase(alliance) ? Alliance.BLUE : Alliance.RED;
        List<PathVisualizer.Problem> problems = new ArrayList<>();
        double half = BioBuzz.ROBOT_HALF_SIZE;
        boolean frame = false;
        boolean wall = false;
        boolean crossed = false;
        for (double[] sample : samples) {
            double t = sample[0];
            double x = sample[1];
            double y = sample[2];
            double heading = sample[3];
            if (!frame && robotHitsBox(x, y, heading, half, BioBuzz.CENTER, BioBuzz.CENTER,
                    BioBuzz.FRAME_HALF_X, BioBuzz.FRAME_HALF_Y)) {
                frame = true;
                problems.add(new PathVisualizer.Problem(String.format(Locale.US,
                        "The robot hits the HIVE frame at %.1f s near (%.0f, %.0f).", t, x, y), t, x, y));
            }
            if (!wall && outsideWalls(x, y, heading, half, 0.5)) {
                wall = true;
                problems.add(new PathVisualizer.Problem(String.format(Locale.US,
                        "The robot runs into a wall at %.1f s near (%.0f, %.0f).", t, x, y), t, x, y));
            }
            if (!crossed && !BioBuzz.robotOnOwnSide(new Pose(x, y, heading), side)) {
                crossed = true;
                problems.add(new PathVisualizer.Problem(String.format(Locale.US,
                        "Crosses to the %s side at %.1f s: not allowed in AUTO (G402).",
                        side.isRed() ? "blue" : "red", t), t, x, y));
            }
        }
        return problems;
    }

    @Override
    public Map<String, double[]> landmarks() {
        BioBuzzPaths paths = controls == null
                ? new BioBuzzPaths(Alliance.RED)
                : new BioBuzzPaths(Alliance.RED, controls.shotDistance, controls.shotSideways);
        Map<String, double[]> landmarks = new LinkedHashMap<>();
        for (StartPosition start : StartPosition.values()) {
            landmarks.put("Start " + start.name().replace('_', ' '), pose(paths.start(start)));
        }
        landmarks.put("Shot 1", pose(paths.firstShot()));
        landmarks.put("Shot 2", pose(paths.secondShot()));
        landmarks.put("Wall FLOWER pickup", pose(paths.wallFlowerPickup()));
        landmarks.put("Far FLOWER pickup", pose(paths.farFlowerPickup()));
        landmarks.put("PARK slot 1", pose(paths.parkHiveSlot()));
        landmarks.put("PARK slot 2", pose(paths.parkCornerSlot()));
        landmarks.put("PARK", pose(paths.park()));
        return landmarks;
    }

    private static double[] pose(Pose pose) {
        return new double[] {round(pose.x), round(pose.y), round(Math.toDegrees(pose.heading))};
    }

    /** Separating-axis test: a square robot (any heading) against an axis-aligned box. */
    public static boolean robotHitsBox(double x, double y, double heading, double half,
                                       double boxX, double boxY, double boxHalfX, double boxHalfY) {
        double dx = boxX - x;
        double dy = boxY - y;
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double[][] axes = {{cos, sin}, {-sin, cos}, {1, 0}, {0, 1}};
        for (double[] axis : axes) {
            double gap = Math.abs(dx * axis[0] + dy * axis[1]);
            double robot = half * (Math.abs(cos * axis[0] + sin * axis[1]) + Math.abs(-sin * axis[0] + cos * axis[1]));
            double box = boxHalfX * Math.abs(axis[0]) + boxHalfY * Math.abs(axis[1]);
            if (gap > robot + box) {
                return false;
            }
        }
        return true;
    }

    /** True when a corner of the robot is more than {@code tolerance} past a wall. */
    public static boolean outsideWalls(double x, double y, double heading, double half, double tolerance) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        for (int i = -1; i <= 1; i += 2) {
            for (int j = -1; j <= 1; j += 2) {
                double cornerX = x + half * (i * cos - j * sin);
                double cornerY = y + half * (i * sin + j * cos);
                if (cornerX < -tolerance || cornerY < -tolerance
                        || cornerX > BioBuzz.FIELD_SIZE + tolerance || cornerY > BioBuzz.FIELD_SIZE + tolerance) {
                    return true;
                }
            }
        }
        return false;
    }

    private static double round(double value) {
        return Math.round(value * 100) / 100.0;
    }
}
