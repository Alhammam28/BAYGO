package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Vector2d;

/**
 * Chooses which of the two CELLS to aim at. The default splits the field at its centre line: in the
 * bottom half (audience side) the robot aims at the NEAR CELL, in the top half at the FAR CELL. That
 * is the CELL whose opening faces the robot, the only one it can score in from there. A small band
 * around the centre line stops the turret flipping back and forth while the robot drives along it.
 */
public class TargetSelector {
    public enum Mode {
        /** Aim at the CELL on the robot's half of the field (bottom half: NEAR, top half: FAR). */
        FIELD_HALF,
        /** Aim at the CELL the HIVE state says is up (the X button / hiveTipped() keeps it right). */
        UP_CELL,
        /** Always the NEAR CELL. */
        NEAR_ONLY,
        /** Always the FAR CELL. */
        FAR_ONLY
    }

    private Mode mode = Mode.FIELD_HALF;
    private double hysteresis = 4;
    private Hive.Cell current;

    public TargetSelector() {
    }

    public TargetSelector(Mode mode, double hysteresisInches) {
        this.mode = mode;
        this.hysteresis = hysteresisInches;
    }

    /** The half a point is in, without any band: y below the centre line is the bottom (NEAR) half. */
    public static Hive.Cell halfOf(Vector2d point) {
        return point.y < BioBuzz.CENTER ? Hive.Cell.NEAR : Hive.Cell.FAR;
    }

    /** The CELL to aim at for a robot at {@code position}. Call every loop. */
    public Hive.Cell select(Vector2d position, Hive hive) {
        switch (mode) {
            case UP_CELL:
                current = hive.getUpCell();
                break;
            case NEAR_ONLY:
                current = Hive.Cell.NEAR;
                break;
            case FAR_ONLY:
                current = Hive.Cell.FAR;
                break;
            default:
                if (current == null) {
                    current = halfOf(position);
                } else if (current == Hive.Cell.NEAR && position.y > BioBuzz.CENTER + hysteresis) {
                    current = Hive.Cell.FAR;
                } else if (current == Hive.Cell.FAR && position.y < BioBuzz.CENTER - hysteresis) {
                    current = Hive.Cell.NEAR;
                }
                break;
        }
        return current;
    }

    public Mode getMode() {
        return mode;
    }

    public void setMode(Mode newMode) {
        mode = newMode;
        current = null;
    }

    public double getHysteresis() {
        return hysteresis;
    }

    public void setHysteresis(double inches) {
        hysteresis = Math.max(0, inches);
    }
}
