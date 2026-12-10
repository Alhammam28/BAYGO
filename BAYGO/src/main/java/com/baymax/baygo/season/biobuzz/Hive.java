package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.shooting.FieldTarget;
import com.baymax.baygo.util.Alliance;

/**
 * One alliance's HIVE: which CELL faces up, where to aim, and where to shoot from.
 *
 * <p>The upward CELL's opening faces out along y and 30 degrees up, so you must shoot from the
 * side it faces: the audience side for the NEAR CELL, the far side for the FAR CELL. Every TIP
 * swaps the CELLS (20 points each).
 */
public class Hive {
    public enum Cell {
        /** The CELL on the audience side. */
        NEAR,
        /** The CELL on the side opposite the audience. */
        FAR;

        public Cell other() {
            return this == NEAR ? FAR : NEAR;
        }
    }

    private final Alliance alliance;
    private Cell upCell;
    private int tipCount;
    private int shotsSinceTip;
    private int assumeTipAfterShots;

    public Hive(Alliance alliance) {
        this.alliance = alliance;
        this.upCell = startingUpCell(alliance);
    }

    /** At the start the CELL pointing at a FLOWER is down: red's NEAR CELL and blue's FAR CELL are up. */
    public static Cell startingUpCell(Alliance alliance) {
        return alliance.isRed() ? Cell.NEAR : Cell.FAR;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public Cell getUpCell() {
        return upCell;
    }

    public void setUpCell(Cell cell) {
        upCell = cell;
        shotsSinceTip = 0;
    }

    /** The HIVE tipped: the other CELL is up now. */
    public void tipped() {
        upCell = upCell.other();
        tipCount++;
        shotsSinceTip = 0;
    }

    public int getTipCount() {
        return tipCount;
    }

    /** Count a launched element; with assumeTipAfterShots set, the HIVE is assumed to tip after that many. */
    public void shotFired() {
        shotsSinceTip++;
        if (assumeTipAfterShots > 0 && shotsSinceTip >= assumeTipAfterShots) {
            tipped();
        }
    }

    public int getShotsSinceTip() {
        return shotsSinceTip;
    }

    public void assumeTipAfterShots(int shots) {
        assumeTipAfterShots = shots;
    }

    /** Pivot of this HIVE on the floor plan. */
    public Vector2d pivot() {
        return BioBuzz.hivePivot(alliance);
    }

    public boolean isUp(Cell cell) {
        return upCell == cell;
    }

    /** Unit vector a CELL's opening faces when it is up: toward the audience (NEAR) or away (FAR). */
    public static Vector2d openingDirection(Cell cell) {
        return cell == Cell.NEAR ? new Vector2d(0, -1) : new Vector2d(0, 1);
    }

    /** Opening direction of the upward CELL. */
    public Vector2d openingDirection() {
        return openingDirection(upCell);
    }

    /** Where to aim at a CELL: centre of its opening when it is up, about 58.3 in above the tiles. */
    public FieldTarget target(Cell cell) {
        Vector2d pivot = pivot();
        double y = pivot.y + openingDirection(cell).y * BioBuzz.CELL_AIM_OFFSET;
        return new FieldTarget(pivot.x, y, BioBuzz.CELL_AIM_HEIGHT);
    }

    /** Aim point of the upward CELL. */
    public FieldTarget target() {
        return target(upCell);
    }

    /** Angle between "straight out of the CELL's opening" and the direction to {@code point} (0 = dead ahead). */
    public double offAxisAngle(Vector2d point, Cell cell) {
        Vector2d toPoint = point.minus(target(cell).position());
        double ahead = toPoint.dot(openingDirection(cell));
        return Math.atan2(Math.abs(toPoint.x), ahead);
    }

    public double offAxisAngle(Vector2d point) {
        return offAxisAngle(point, upCell);
    }

    /** True when {@code point} is in front of the CELL's opening, within {@code maxOffAxis} of straight ahead. */
    public boolean isInFront(Vector2d point, double maxOffAxis, Cell cell) {
        return offAxisAngle(point, cell) <= maxOffAxis;
    }

    public boolean isInFront(Vector2d point, double maxOffAxis) {
        return isInFront(point, maxOffAxis, upCell);
    }

    /** The half of the field a CELL is shot from: NEAR from the bottom (audience) half, FAR from the top half. */
    public static String halfName(Cell cell) {
        return cell == Cell.NEAR ? "bottom half (audience side)" : "top half (far side)";
    }

    /** Which half of the field to shoot from right now, for telemetry. */
    public String shootingSide() {
        return halfName(upCell);
    }

    /**
     * A robot pose to shoot at {@code cell} from: {@code distance} in front of it, moved
     * {@code sideways} toward this alliance's wall (away from the centre line), facing the target.
     */
    public Pose shootingPose(Cell cell, double distance, double sideways) {
        FieldTarget target = target(cell);
        double towardOwnWall = alliance.isRed() ? -1 : 1;
        Vector2d spot = new Vector2d(target.x + towardOwnWall * sideways, target.y + openingDirection(cell).y * distance);
        return new Pose(spot.x, spot.y, spot.angleTo(target.position()));
    }

    /** Shooting pose for the upward CELL. */
    public Pose shootingPose(double distance, double sideways) {
        return shootingPose(upCell, distance, sideways);
    }
}
