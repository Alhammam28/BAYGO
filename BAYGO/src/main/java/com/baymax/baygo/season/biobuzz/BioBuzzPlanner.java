package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.dashboard.DashboardPlanner;
import com.baymax.baygo.dashboard.Json;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Routine;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator.Plan;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator.RobotRun;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator.TimedStep;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator.Volley;
import com.baymax.baygo.shooting.FieldTarget;
import com.baymax.baygo.util.Alliance;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * BIOBUZZ for the dashboard's Auto Planner: the real auto routines on the real follower, two
 * robots at once, with draggable pickup, park and shooting spots.
 */
public final class BioBuzzPlanner implements DashboardPlanner {
    public static final String NONE = "NONE";
    private static final String[] COLORS = {"#F2C230", "#c084fc"};

    private final FollowerConstants follower;
    private final DriverControls controls;
    private final AutoTiming timing;
    private final BioBuzzSpots spots;
    /** Strafe compensation of the drivetrain (MecanumConstants.strafeMultiplier). */
    public double strafeMultiplier = 1.25;

    /**
     * Uses the team's own settings, so the plan changes when they are tuned. Spots are always
     * {@link BioBuzz#SPOTS}, the ones every BIOBUZZ path uses.
     */
    public BioBuzzPlanner(FollowerConstants follower, DriverControls controls, AutoTiming timing) {
        this.follower = follower;
        this.controls = controls;
        this.timing = timing;
        this.spots = BioBuzz.SPOTS;
    }

    @Override
    public Map<String, List<String>> options() {
        Map<String, List<String>> options = new LinkedHashMap<>();
        options.put("alliance", names(Alliance.values()));
        options.put("routine", names(Routine.values()));
        options.put("start", names(StartPosition.values()));
        List<String> partners = new ArrayList<>();
        partners.add(NONE);
        partners.addAll(names(Routine.values()));
        options.put("partner", partners);
        options.put("partnerStart", names(StartPosition.values()));
        return options;
    }

    @Override
    public Map<String, String> defaults() {
        Map<String, String> defaults = new LinkedHashMap<>();
        defaults.put("alliance", Alliance.RED.name());
        defaults.put("routine", Routine.CYCLE.name());
        defaults.put("start", StartPosition.CELL_SIDE.name());
        defaults.put("partner", Routine.SUPPORT.name());
        defaults.put("partnerStart", StartPosition.OTHER_SIDE.name());
        return defaults;
    }

    @Override
    public synchronized String plan(Map<String, String> requested) {
        Map<String, String> choices = withDefaults(requested);
        Alliance alliance = choice(choices, "alliance", Alliance.class, Alliance.RED);
        Routine routine = choice(choices, "routine", Routine.class, Routine.CYCLE);
        StartPosition start = choice(choices, "start", StartPosition.class, StartPosition.CELL_SIDE);
        String partnerName = choices.get("partner");
        Routine partner = partnerName == null || partnerName.equals(NONE) ? null : choice(choices, "partner", Routine.class, null);
        StartPosition partnerStart = choice(choices, "partnerStart", StartPosition.class, BioBuzzAutoPlan.partnerStart(start));

        BioBuzzAutoSimulator.Settings settings = new BioBuzzAutoSimulator.Settings();
        settings.follower = follower;
        settings.shotDistance = controls.shotDistance;
        settings.shotSideways = controls.shotSideways;
        settings.timing = timing;
        settings.strafeMultiplier = strafeMultiplier;
        Plan plan = BioBuzzAutoSimulator.plan(alliance, routine, start, partner, partnerStart, settings);
        return toJson(plan, alliance);
    }

    @Override
    public synchronized boolean moveSpot(String spot, double x, double y, Map<String, String> requested) {
        Map<String, String> choices = withDefaults(requested);
        Alliance alliance = choice(choices, "alliance", Alliance.class, Alliance.RED);
        Pose red = BioBuzz.forAlliance(new Pose(x, y), alliance);
        switch (spot) {
            case "wallFlower":
                spots.wallFlowerX = MathUtil.clamp(red.x, 9, 63);
                spots.wallFlowerY = MathUtil.clamp(red.y, 9, 135);
                return true;
            case "farFlower":
                spots.farFlowerX = MathUtil.clamp(red.x, 9, 63);
                spots.farFlowerY = MathUtil.clamp(red.y, 9, 135);
                return true;
            case "park":
                spots.parkX = MathUtil.clamp(red.x, 9, 19.9);
                spots.parkY = MathUtil.clamp(red.y, 88, 128);
                return true;
            case "parkHive":
                spots.parkX = MathUtil.clamp(red.x, 9, 19.9);
                spots.parkHiveSlotY = MathUtil.clamp(red.y, 88, 128);
                return true;
            case "parkCorner":
                spots.parkX = MathUtil.clamp(red.x, 9, 19.9);
                spots.parkCornerSlotY = MathUtil.clamp(red.y, 88, 128);
                return true;
            case "shot1":
            case "shot2":
                // Both shooting spots share distance and sideways (DriverControls), measured on the red HIVE.
                Hive.Cell cell = spot.equals("shot1") ? Hive.startingUpCell(Alliance.RED) : Hive.startingUpCell(Alliance.RED).other();
                FieldTarget target = new Hive(Alliance.RED).target(cell);
                double distance = (red.y - target.y) * Hive.openingDirection(cell).y;
                double sideways = target.x - red.x;
                controls.shotDistance = Math.round(MathUtil.clamp(distance, 14, 70) * 2) / 2.0;
                controls.shotSideways = Math.round(MathUtil.clamp(sideways, -30, 30) * 2) / 2.0;
                return true;
            default:
                return false;
        }
    }

    /** Missing choices fall back to {@link #defaults()}, so a bare /api/plan shows the default match. */
    private Map<String, String> withDefaults(Map<String, String> requested) {
        Map<String, String> choices = defaults();
        if (requested != null) {
            for (Map.Entry<String, String> entry : requested.entrySet()) {
                if (entry.getValue() != null && !entry.getValue().isEmpty()) {
                    choices.put(entry.getKey(), entry.getValue());
                }
            }
        }
        return choices;
    }

    // ---------------------------------------------------------------- JSON

    private String toJson(Plan plan, Alliance alliance) {
        Map<String, Object> json = new LinkedHashMap<>();
        json.put("alliance", alliance.name());
        json.put("duration", BioBuzzAutoSimulator.AUTO_SECONDS);
        json.put("parkReserve", timing.parkReserve);
        json.put("startUpCell", Hive.startingUpCell(alliance).name());
        Hive hive = new Hive(alliance);
        Map<String, Object> cells = new LinkedHashMap<>();
        for (Hive.Cell cell : Hive.Cell.values()) {
            FieldTarget target = hive.target(cell);
            cells.put(cell.name(), new double[] {target.x, target.y});
        }
        json.put("cells", cells);
        json.put("pivot", new double[] {hive.pivot().x, hive.pivot().y});

        List<Object> robots = new ArrayList<>();
        Set<String> usedSpots = new LinkedHashSet<>();
        for (int i = 0; i < plan.robots.size(); i++) {
            RobotRun run = plan.robots.get(i);
            Map<String, Object> robot = new LinkedHashMap<>();
            robot.put("name", BioBuzzAutoSimulator.robotName(i));
            robot.put("routine", run.routine.name());
            robot.put("start", run.start.name());
            robot.put("color", COLORS[i % COLORS.length]);
            List<Object> steps = new ArrayList<>();
            for (TimedStep step : run.steps) {
                Map<String, Object> item = new LinkedHashMap<>();
                item.put("label", step.label);
                item.put("kind", step.kind.name());
                item.put("t0", round(step.start));
                item.put("t1", round(step.end));
                if (step.points.length > 0) {
                    item.put("pts", step.points);
                }
                steps.add(item);
            }
            robot.put("steps", steps);
            robot.put("samples", run.samples);
            robot.put("leave", Double.isNaN(run.leaveTime) ? null : round(run.leaveTime));
            robot.put("finish", Double.isNaN(run.finishTime) ? null : round(run.finishTime));
            robot.put("driving", round(run.drivingSeconds));
            robot.put("parked", run.parked);
            robot.put("parkSafety", run.parkSafetyUsed);
            robots.add(robot);
            usedSpots.addAll(spotsFor(run.routine));
        }
        json.put("robots", robots);

        List<Object> volleys = new ArrayList<>();
        for (Volley volley : plan.volleys) {
            Map<String, Object> item = new LinkedHashMap<>();
            item.put("robot", volley.robot);
            item.put("label", volley.label);
            item.put("t0", round(volley.start));
            item.put("t1", round(volley.end));
            item.put("cell", volley.cell.name());
            item.put("valid", volley.valid);
            volleys.add(item);
        }
        json.put("volleys", volleys);
        List<Double> tips = new ArrayList<>();
        for (double tip : plan.tips) {
            tips.add(round(tip));
        }
        json.put("tips", tips);
        Map<String, Object> points = new LinkedHashMap<>();
        points.put("leave", plan.leavePoints);
        points.put("park", plan.parkPoints);
        points.put("tips", plan.tipPoints);
        points.put("total", plan.totalPoints());
        json.put("points", points);
        json.put("warnings", plan.warnings);
        List<double[]> contacts = new ArrayList<>();
        for (BioBuzzAutoSimulator.Contact contact : plan.contacts) {
            contacts.add(new double[] {round(contact.start), round(contact.end), round(contact.x), round(contact.y)});
        }
        json.put("contacts", contacts);

        BioBuzzPaths paths = new BioBuzzPaths(alliance, controls.shotDistance, controls.shotSideways);
        List<Object> spotList = new ArrayList<>();
        for (String id : usedSpots) {
            Pose pose = spotPose(id, paths);
            Map<String, Object> item = new LinkedHashMap<>();
            item.put("id", id);
            item.put("label", spotLabel(id));
            item.put("x", round(pose.x));
            item.put("y", round(pose.y));
            item.put("h", Math.round(pose.heading * 1000) / 1000.0);
            spotList.add(item);
        }
        json.put("spots", spotList);
        return Json.toJson(json);
    }

    private static List<String> spotsFor(Routine routine) {
        switch (routine) {
            case FULL:
                return Arrays.asList("shot1", "wallFlower", "shot2", "park");
            case CYCLE:
                return Arrays.asList("shot1", "wallFlower", "parkHive");
            case SUPPORT:
                return Arrays.asList("farFlower", "parkCorner");
            case SHOOT_AND_PARK:
                return Arrays.asList("shot1", "park");
            default:
                return Arrays.asList("park");
        }
    }

    private static Pose spotPose(String id, BioBuzzPaths paths) {
        switch (id) {
            case "shot1":
                return paths.firstShot();
            case "shot2":
                return paths.secondShot();
            case "wallFlower":
                return paths.wallFlowerPickup();
            case "farFlower":
                return paths.farFlowerPickup();
            case "parkHive":
                return paths.parkHiveSlot();
            case "parkCorner":
                return paths.parkCornerSlot();
            default:
                return paths.park();
        }
    }

    private static String spotLabel(String id) {
        switch (id) {
            case "shot1":
                return "shot 1";
            case "shot2":
                return "shot 2";
            case "wallFlower":
                return "wall FLOWER pickup";
            case "farFlower":
                return "far FLOWER pickup";
            case "parkHive":
                return "PARK slot 1";
            case "parkCorner":
                return "PARK slot 2";
            default:
                return "PARK";
        }
    }

    private static <E extends Enum<E>> E choice(Map<String, String> choices, String key, Class<E> type, E fallback) {
        String value = choices.get(key);
        if (value == null) {
            return fallback;
        }
        for (E constant : type.getEnumConstants()) {
            if (constant.name().equalsIgnoreCase(value)) {
                return constant;
            }
        }
        return fallback;
    }

    private static List<String> names(Enum<?>[] values) {
        List<String> names = new ArrayList<>();
        for (Enum<?> value : values) {
            names.add(value.name());
        }
        return names;
    }

    private static double round(double value) {
        return Math.round(value * 100) / 100.0;
    }
}
