package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.Pose;

/**
 * Where the autonomous picks up and parks, written for RED (blue is rotated 180 degrees).
 * Tunable from the dashboard ("Spots") and draggable in the Auto Planner; every path that uses
 * them changes with them. The shooting spot is BaygoConfig.CONTROLS.shotDistance / shotSideways.
 */
public class BioBuzzSpots {
    @Tune(help = "Wall FLOWER pickup, x (red, inches)", min = 9, max = 63, step = 0.5)
    public double wallFlowerX = 20;
    @Tune(help = "Wall FLOWER pickup, y", min = 9, max = 135, step = 0.5)
    public double wallFlowerY = 48;
    @Tune(degrees = true, help = "Heading while pulling POLLEN out of the wall FLOWER", step = 5)
    public double wallFlowerHeading = Math.PI;
    @Tune(help = "Far FLOWER pickup, x", min = 9, max = 63, step = 0.5)
    public double farFlowerX = 48;
    @Tune(help = "Far FLOWER pickup, y", min = 9, max = 135, step = 0.5)
    public double farFlowerY = 124;
    @Tune(degrees = true, help = "Heading while pulling POLLEN out of the far FLOWER", step = 5)
    public double farFlowerHeading = Math.PI / 2;
    @Tune(help = "PARK spot x (partly in the LOADING ZONE: x below 20)", min = 9, max = 19.9, step = 0.5)
    public double parkX = 14;
    @Tune(help = "PARK spot y when parking alone", min = 88, max = 128, step = 0.5)
    public double parkY = BioBuzz.RED_LOADING_ZONE_CENTER_Y;
    @Tune(help = "PARK slot y for the CYCLE robot (HIVE side)", min = 88, max = 128, step = 0.5)
    public double parkHiveSlotY = BioBuzz.RED_LOADING_ZONE_CENTER_Y - 11;
    @Tune(help = "PARK slot y for the SUPPORT robot (corner side)", min = 88, max = 128, step = 0.5)
    public double parkCornerSlotY = BioBuzz.RED_LOADING_ZONE_CENTER_Y + 11;

    public Pose wallFlowerPickup() {
        return new Pose(wallFlowerX, wallFlowerY, wallFlowerHeading);
    }

    public Pose farFlowerPickup() {
        return new Pose(farFlowerX, farFlowerY, farFlowerHeading);
    }

    public Pose park() {
        return new Pose(parkX, parkY, Math.PI / 2);
    }

    public Pose parkHiveSlot() {
        return new Pose(parkX, parkHiveSlotY, Math.PI / 2);
    }

    public Pose parkCornerSlot() {
        return new Pose(parkX, parkCornerSlotY, Math.PI / 2);
    }
}
