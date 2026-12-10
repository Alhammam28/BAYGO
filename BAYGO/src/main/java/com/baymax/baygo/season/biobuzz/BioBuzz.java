package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.util.Alliance;

/**
 * BIOBUZZ (2026-2027) field model, from the Competition Manual (TU12, sections 9 and 10).
 *
 * <p>Coordinates: inches, origin in the field corner on the audience side next to the red
 * ALLIANCE AREA (tile A1). +X points toward the blue ALLIANCE AREA (columns A to F) and +Y points
 * away from the audience (rows 1 to 6). Heading 0 faces the blue wall, 90 degrees faces away from
 * the audience. The blue half is the red half rotated 180 degrees about the field centre, so every
 * position below is written for RED and converted with {@link #forAlliance}.
 */
public final class BioBuzz {
    public static final double FIELD_SIZE = 144;
    public static final double CENTER = 72;
    public static final double TILE = 24;

    // ---------------------------------------------------------------- HIVE (manual 9.6)
    /** Red HIVE to blue HIVE, centre to centre. Red is on the red (low x) side. */
    public static final double HIVE_SPACING = 25.5;
    public static final double PIVOT_HEIGHT = 43.95;
    /** Each HIVE rests tipped 30 degrees, one CELL up and one down. */
    public static final double HIVE_TILT = Math.toRadians(30);
    /** Pivot to the outer end of a CELL, along the HIVE (42.91 in overall). */
    public static final double CELL_REACH = 42.91 / 2;
    /** Lowest and highest points of the upward CELL's opening above the tiles. */
    public static final double CELL_OPENING_BOTTOM = 53.5;
    public static final double CELL_OPENING_TOP = 65.6;
    /** Area centre of the 20 x 14 in pentagon opening, measured from its bottom edge. */
    private static final double OPENING_CENTROID = 5.56;
    /** Height of the aim point: centre of the upward CELL's opening (about 58.3 in). */
    public static final double CELL_AIM_HEIGHT;
    /** Horizontal distance along y from the pivot to that aim point (about 16.5 in). */
    public static final double CELL_AIM_OFFSET;

    static {
        double sin = Math.sin(HIVE_TILT);
        double cos = Math.cos(HIVE_TILT);
        double bottomEdge = (CELL_OPENING_BOTTOM - PIVOT_HEIGHT - CELL_REACH * sin) / cos;
        double aim = bottomEdge + OPENING_CENTROID;
        CELL_AIM_HEIGHT = PIVOT_HEIGHT + CELL_REACH * sin + aim * cos;
        CELL_AIM_OFFSET = CELL_REACH * cos - aim * sin;
    }

    /** HIVE frame footprint on the tiles: 49.46 in along x by 38.95 in along y, centred. */
    public static final double FRAME_HALF_X = 49.46 / 2;
    public static final double FRAME_HALF_Y = 38.95 / 2;

    // ---------------------------------------------------------------- FLOWERS, GARDEN, LOADING ZONE
    public static final double FLOWER_TOP_HEIGHT = 21.5;
    /** Red-side FLOWERS: on the red alliance wall and on the far wall. */
    public static final Vector2d RED_WALL_FLOWER = new Vector2d(0, 48);
    public static final Vector2d RED_FAR_FLOWER = new Vector2d(48, 144);
    /** Red GARDEN: 23 in along the audience wall from the red corner (4 POLLEN at the start). */
    public static final double GARDEN_LENGTH = 23;
    /** Red LOADING ZONE: on the red alliance wall, 23 in wide along y and 11 in deep. */
    public static final double LOADING_ZONE_DEPTH = 11;
    public static final double LOADING_ZONE_WIDTH = 23;
    public static final double RED_LOADING_ZONE_CENTER_Y = 108;

    // ---------------------------------------------------------------- robot
    /** Half of the 18 in starting size; used for start poses and checks. */
    public static final double ROBOT_HALF_SIZE = 9;
    /** Circle around an 18 in square robot. */
    public static final double ROBOT_RADIUS = ROBOT_HALF_SIZE * Math.sqrt(2);

    // ---------------------------------------------------------------- red poses (blue: forAlliance)
    /** Start against the audience wall, in front of the red HIVE's first upward CELL. */
    public static final Pose RED_START_CELL_SIDE = Pose.degrees(50, ROBOT_HALF_SIZE, 90);
    /** Start against the red alliance wall, audience half, below the wall FLOWER. */
    public static final Pose RED_START_ALLIANCE_WALL = Pose.degrees(ROBOT_HALF_SIZE, 24, 0);
    /** Start against the far wall, between the LOADING ZONE and the far FLOWER. */
    public static final Pose RED_START_OTHER_SIDE = Pose.degrees(24, FIELD_SIZE - ROBOT_HALF_SIZE, -90);
    /** Facing the wall FLOWER to pull POLLEN out of its bottom opening (tune for your intake). */
    public static final Pose RED_WALL_FLOWER_PICKUP = Pose.degrees(20, 48, 180);
    /** Facing the far FLOWER. */
    public static final Pose RED_FAR_FLOWER_PICKUP = Pose.degrees(48, 124, 90);
    /** Sweep along the GARDEN with the intake toward the audience wall. */
    public static final Pose RED_GARDEN_SWEEP_START = Pose.degrees(30, 15, -90);
    public static final Pose RED_GARDEN_SWEEP_END = Pose.degrees(10, 15, -90);
    /** Partly inside the red LOADING ZONE: counts as PARK. */
    public static final Pose RED_PARK = Pose.degrees(14, RED_LOADING_ZONE_CENTER_Y, 90);
    /**
     * Two robots parking together (4 in apart, both partly in the LOADING ZONE): the CYCLE robot
     * takes the half nearer the HIVE, the SUPPORT robot the half nearer the field corner.
     */
    public static final Pose RED_PARK_HIVE_SLOT = Pose.degrees(14, RED_LOADING_ZONE_CENTER_Y - 11, 90);
    public static final Pose RED_PARK_CORNER_SLOT = Pose.degrees(14, RED_LOADING_ZONE_CENTER_Y + 11, 90);

    /** Pickup and park spots used by every path; tunable ("Spots") and draggable in the Auto Planner. */
    public static final BioBuzzSpots SPOTS = new BioBuzzSpots();

    private BioBuzz() {
    }

    // ---------------------------------------------------------------- alliance helpers

    /** A red pose for {@code alliance} (blue: rotated 180 degrees). Also converts blue back to red. */
    public static Pose forAlliance(Pose redPose, Alliance alliance) {
        return alliance.isRed() ? redPose : redPose.rotate180(FIELD_SIZE);
    }

    public static Vector2d forAlliance(Vector2d redPoint, Alliance alliance) {
        return alliance.isRed() ? redPoint : redPoint.rotate180(FIELD_SIZE);
    }

    /** Pivot of this alliance's HIVE on the floor plan. */
    public static Vector2d hivePivot(Alliance alliance) {
        return forAlliance(new Vector2d(CENTER - HIVE_SPACING / 2, CENTER), alliance);
    }

    public static Vector2d loadingZoneCenter(Alliance alliance) {
        return forAlliance(new Vector2d(LOADING_ZONE_DEPTH / 2, RED_LOADING_ZONE_CENTER_Y), alliance);
    }

    /** Pushing the stick forward drives away from this alliance's drivers (red: +x). */
    public static double driverForward(Alliance alliance) {
        return alliance.isRed() ? 0 : Math.PI;
    }

    // ---------------------------------------------------------------- zone checks

    /** Columns A-C belong to red and D-F to blue (rules G304 and G402). */
    public static boolean isOnOwnSide(Vector2d point, Alliance alliance) {
        return alliance.isRed() ? point.x <= CENTER : point.x >= CENTER;
    }

    /** The whole 18 in robot is on its own side. */
    public static boolean robotOnOwnSide(Pose pose, Alliance alliance) {
        return alliance.isRed() ? pose.x + ROBOT_HALF_SIZE <= CENTER : pose.x - ROBOT_HALF_SIZE >= CENTER;
    }

    /** PARK: some part of the robot (18 in square) is inside this alliance's LOADING ZONE. */
    public static boolean robotInLoadingZone(Pose pose, Alliance alliance) {
        Pose red = forAlliance(pose, alliance);
        double zoneMinY = RED_LOADING_ZONE_CENTER_Y - LOADING_ZONE_WIDTH / 2;
        double zoneMaxY = RED_LOADING_ZONE_CENTER_Y + LOADING_ZONE_WIDTH / 2;
        return red.x - ROBOT_HALF_SIZE < LOADING_ZONE_DEPTH
                && red.y + ROBOT_HALF_SIZE > zoneMinY
                && red.y - ROBOT_HALF_SIZE < zoneMaxY;
    }

    /** Distance from a point to the HIVE frame footprint (0 when inside it). */
    public static double distanceToFrame(Vector2d point) {
        double dx = Math.max(Math.abs(point.x - CENTER) - FRAME_HALF_X, 0);
        double dy = Math.max(Math.abs(point.y - CENTER) - FRAME_HALF_Y, 0);
        return Math.sqrt(dx * dx + dy * dy);
    }

    /** Distance from a point to the nearest perimeter wall. */
    public static double distanceToWalls(Vector2d point) {
        return Math.min(Math.min(point.x, FIELD_SIZE - point.x), Math.min(point.y, FIELD_SIZE - point.y));
    }

    // ---------------------------------------------------------------- safe paths

    /**
     * Path from {@code from} to {@code to} that keeps the robot clear of the HIVE frame: a straight
     * line when that is clear, otherwise a curve around the frame on this alliance's wall side.
     */
    public static PathChain safePath(Pose from, Pose to, Alliance alliance) {
        PathChain straight = new PathBuilder(from).lineTo(to).build();
        if (minimumFrameClearance(straight) >= ROBOT_RADIUS) {
            return straight;
        }
        double sideX = CENTER - FRAME_HALF_X - ROBOT_RADIUS - 10;
        Pose redFrom = forAlliance(from, alliance);
        Pose redTo = forAlliance(to, alliance);
        double controlX = Math.min(sideX, Math.min(redFrom.x, redTo.x));
        double rise = redTo.y - redFrom.y;
        Pose control1 = forAlliance(new Pose(controlX, redFrom.y + rise / 3), alliance);
        Pose control2 = forAlliance(new Pose(controlX, redFrom.y + 2 * rise / 3), alliance);
        PathChain around = new PathBuilder(from).curveTo(control1, control2, to).build();
        if (minimumFrameClearance(around) >= ROBOT_RADIUS) {
            return around;
        }
        Pose corner1 = forAlliance(new Pose(sideX, redFrom.y, redFrom.heading), alliance);
        Pose corner2 = forAlliance(new Pose(sideX, redTo.y, redTo.heading), alliance);
        return new PathBuilder(from).lineTo(corner1).lineTo(corner2).lineTo(to).build();
    }

    /** Smallest distance between the path's centre line and the HIVE frame, sampled. */
    /** Router around the HIVE frame for the 18 in robot (corner radius plus 2 in). */
    public static com.baymax.baygo.paths.ObstacleRouter router() {
        return new com.baymax.baygo.paths.ObstacleRouter(FIELD_SIZE, ROBOT_RADIUS + 2)
                .box(CENTER, CENTER, FRAME_HALF_X, FRAME_HALF_Y);
    }

    /**
     * The shortest smooth path from {@code from} to {@code to} that keeps the robot clear of the
     * HIVE frame (any alliance; used by TeleOp auto-driving and the Visualizer's Route button).
     */
    public static PathChain routedPath(Pose from, Pose to) {
        com.baymax.baygo.paths.ObstacleRouter router = router();
        java.util.List<Vector2d> waypoints = router.route(from.position(), to.position());
        PathChain chain = router.chain(from, to, waypoints);
        if (waypoints.size() > 2 && !router.isClear(chain, 1.0)) {
            router.cornerRadius = 0.01;
            chain = router.chain(from, to, waypoints);
        }
        return chain;
    }

    public static double minimumFrameClearance(PathChain chain) {
        double minimum = Double.POSITIVE_INFINITY;
        for (int index = 0; index < chain.size(); index++) {
            Path path = chain.getPath(index);
            for (int sample = 0; sample <= 60; sample++) {
                minimum = Math.min(minimum, distanceToFrame(path.getCurve().point(sample / 60.0)));
            }
        }
        return minimum;
    }
}
