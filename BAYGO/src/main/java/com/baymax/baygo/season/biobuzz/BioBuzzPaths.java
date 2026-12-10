package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.util.Alliance;

/**
 * Ready-made BIOBUZZ autonomous paths for either alliance. Every path keeps the robot on its own
 * side and clear of the HIVE frame. "First shot" is in front of the CELL that is up at the start;
 * "second shot" is in front of the other CELL, after the first TIP.
 */
public class BioBuzzPaths {
    private final Alliance alliance;
    private final double shotDistance;
    private final double shotSideways;

    public BioBuzzPaths(Alliance alliance) {
        this(alliance, 36, 9);
    }

    /**
     * @param shotDistance how far in front of the CELL to shoot from (inches)
     * @param shotSideways how far toward your own wall to slide the shooting spot (inches)
     */
    public BioBuzzPaths(Alliance alliance, double shotDistance, double shotSideways) {
        this.alliance = alliance;
        this.shotDistance = shotDistance;
        this.shotSideways = shotSideways;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    // ---------------------------------------------------------------- poses

    public Pose start(StartPosition position) {
        return position.pose(alliance);
    }

    public Pose firstShot() {
        return hiveWith(Hive.startingUpCell(alliance)).shootingPose(shotDistance, shotSideways);
    }

    public Pose secondShot() {
        return hiveWith(Hive.startingUpCell(alliance).other()).shootingPose(shotDistance, shotSideways);
    }

    public Pose wallFlowerPickup() {
        return at(BioBuzz.SPOTS.wallFlowerPickup());
    }

    public Pose farFlowerPickup() {
        return at(BioBuzz.SPOTS.farFlowerPickup());
    }

    public Pose gardenSweepStart() {
        return at(BioBuzz.RED_GARDEN_SWEEP_START);
    }

    public Pose gardenSweepEnd() {
        return at(BioBuzz.RED_GARDEN_SWEEP_END);
    }

    public Pose park() {
        return at(BioBuzz.SPOTS.park());
    }

    /** PARK next to a partner: the LOADING ZONE half nearer the HIVE (CYCLE robot). */
    public Pose parkHiveSlot() {
        return at(BioBuzz.SPOTS.parkHiveSlot());
    }

    /** PARK next to a partner: the LOADING ZONE half nearer the field corner (SUPPORT robot). */
    public Pose parkCornerSlot() {
        return at(BioBuzz.SPOTS.parkCornerSlot());
    }

    // ---------------------------------------------------------------- paths

    public PathChain startToFirstShot(StartPosition position) {
        return BioBuzz.safePath(start(position), firstShot(), alliance);
    }

    public PathChain firstShotToWallFlower() {
        return BioBuzz.safePath(firstShot(), wallFlowerPickup(), alliance);
    }

    public PathChain wallFlowerToSecondShot() {
        return BioBuzz.safePath(wallFlowerPickup(), secondShot(), alliance);
    }

    /** CYCLE robot: back from the wall FLOWER to the first CELL's spot, without leaving that half. */
    public PathChain wallFlowerToFirstShot() {
        return BioBuzz.safePath(wallFlowerPickup(), firstShot(), alliance);
    }

    /** To the GARDEN, then a slow sweep along it with the intake running. */
    public PathChain firstShotToGarden() {
        return new PathBuilder(firstShot())
                .lineTo(gardenSweepStart())
                .lineTo(gardenSweepEnd()).maxPower(0.5)
                .build();
    }

    public PathChain gardenToSecondShot() {
        return BioBuzz.safePath(gardenSweepEnd(), secondShot(), alliance);
    }

    /** From a start straight to the FLOWER on the second CELL's half (SUPPORT robot). */
    public PathChain startToFarFlower(StartPosition position) {
        return BioBuzz.safePath(start(position), farFlowerPickup(), alliance);
    }

    public PathChain secondShotToFarFlower() {
        return BioBuzz.safePath(secondShot(), farFlowerPickup(), alliance);
    }

    public PathChain farFlowerToSecondShot() {
        return BioBuzz.safePath(farFlowerPickup(), secondShot(), alliance);
    }

    /** SUPPORT robot: from the far FLOWER straight into its LOADING ZONE slot (same half). */
    public PathChain farFlowerToPark() {
        return BioBuzz.safePath(farFlowerPickup(), parkCornerSlot(), alliance);
    }

    public PathChain secondShotToPark() {
        return BioBuzz.safePath(secondShot(), park(), alliance);
    }

    public PathChain firstShotToPark() {
        return BioBuzz.safePath(firstShot(), park(), alliance);
    }

    /** CYCLE robot: from its shooting spot into the LOADING ZONE slot that leaves room for SUPPORT. */
    public PathChain firstShotToParkHiveSlot() {
        return BioBuzz.safePath(firstShot(), parkHiveSlot(), alliance);
    }

    /** LEAVE and PARK only (no shooting). */
    public PathChain startToPark(StartPosition position) {
        return BioBuzz.safePath(start(position), park(), alliance);
    }

    private Hive hiveWith(Hive.Cell cell) {
        Hive hive = new Hive(alliance);
        hive.setUpCell(cell);
        return hive;
    }

    private Pose at(Pose redPose) {
        return BioBuzz.forAlliance(redPose, alliance);
    }
}
