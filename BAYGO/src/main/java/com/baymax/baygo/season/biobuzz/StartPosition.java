package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.util.Alliance;

/** Legal starting spots (G304): own side, touching the wall, clear of FLOWERS and the LOADING ZONE. */
public enum StartPosition {
    /** In front of your HIVE's first upward CELL (red: audience wall, blue: far wall). */
    CELL_SIDE(BioBuzz.RED_START_CELL_SIDE),
    /** Against your own alliance wall. */
    ALLIANCE_WALL(BioBuzz.RED_START_ALLIANCE_WALL),
    /** Behind your HIVE (red: far wall, blue: audience wall). */
    OTHER_SIDE(BioBuzz.RED_START_OTHER_SIDE);

    private final Pose redPose;

    StartPosition(Pose redPose) {
        this.redPose = redPose;
    }

    public Pose pose(Alliance alliance) {
        return BioBuzz.forAlliance(redPose, alliance);
    }

    /** Which wall this is, in words, for the driver station. */
    public String wallName(Alliance alliance) {
        switch (this) {
            case CELL_SIDE:
                return alliance.isRed() ? "audience wall" : "far wall";
            case ALLIANCE_WALL:
                return alliance.isRed() ? "red alliance wall" : "blue alliance wall";
            default:
                return alliance.isRed() ? "far wall" : "audience wall";
        }
    }

    public StartPosition next() {
        StartPosition[] all = values();
        return all[(ordinal() + 1) % all.length];
    }

    public StartPosition previous() {
        StartPosition[] all = values();
        return all[(ordinal() + all.length - 1) % all.length];
    }
}
