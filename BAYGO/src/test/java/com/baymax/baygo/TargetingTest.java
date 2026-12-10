package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzPaths;
import com.baymax.baygo.season.biobuzz.Hive;
import com.baymax.baygo.season.biobuzz.HiveAiming;
import com.baymax.baygo.season.biobuzz.TargetSelector;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

/** "Split the field in half": bottom half aims at the NEAR CELL, top half at the FAR CELL. */
public class TargetingTest {
    private static final double EPS = 1e-6;

    @Test
    public void fieldHalfPicksTheCellFacingTheRobot() {
        for (Alliance alliance : Alliance.values()) {
            Hive hive = new Hive(alliance);
            assertEquals(Hive.Cell.NEAR, new TargetSelector().select(new Vector2d(50, 20), hive));
            assertEquals(Hive.Cell.FAR, new TargetSelector().select(new Vector2d(50, 120), hive));
            assertEquals(Hive.Cell.NEAR, new TargetSelector().select(new Vector2d(100, 20), hive));
            assertEquals(Hive.Cell.FAR, new TargetSelector().select(new Vector2d(100, 120), hive));
        }
    }

    @Test
    public void bandAroundTheCentreLineStopsFlipping() {
        Hive hive = new Hive(Alliance.RED);
        TargetSelector selector = new TargetSelector(TargetSelector.Mode.FIELD_HALF, 4);
        assertEquals(Hive.Cell.NEAR, selector.select(new Vector2d(20, 60), hive));
        assertEquals(Hive.Cell.NEAR, selector.select(new Vector2d(20, 74), hive));
        assertEquals(Hive.Cell.FAR, selector.select(new Vector2d(20, 77), hive));
        assertEquals(Hive.Cell.FAR, selector.select(new Vector2d(20, 70), hive));
        assertEquals(Hive.Cell.NEAR, selector.select(new Vector2d(20, 67), hive));
    }

    @Test
    public void otherModes() {
        Hive hive = new Hive(Alliance.RED);
        TargetSelector byState = new TargetSelector(TargetSelector.Mode.UP_CELL, 4);
        assertEquals(Hive.Cell.NEAR, byState.select(new Vector2d(50, 120), hive));
        hive.tipped();
        assertEquals(Hive.Cell.FAR, byState.select(new Vector2d(50, 20), hive));
        assertEquals(Hive.Cell.NEAR, new TargetSelector(TargetSelector.Mode.NEAR_ONLY, 4).select(new Vector2d(50, 120), hive));
        assertEquals(Hive.Cell.FAR, new TargetSelector(TargetSelector.Mode.FAR_ONLY, 4).select(new Vector2d(50, 20), hive));
    }

    @Test
    public void turretSwingsAcrossTheCentreLine() {
        HiveAiming aiming = new HiveAiming(new Hive(Alliance.RED), new TargetSelector(), new ShotSolver());
        aiming.update(new Pose(50, 20, 0), Pose.ZERO);
        assertEquals(Hive.Cell.NEAR, aiming.getTargetCell());
        assertEquals(72 - BioBuzz.CELL_AIM_OFFSET, aiming.getShot().target.y, EPS);
        assertTrue(aiming.getShot().fieldAngle > 0);

        aiming.update(new Pose(50, 124, 0), Pose.ZERO);
        assertEquals(Hive.Cell.FAR, aiming.getTargetCell());
        assertEquals(72 + BioBuzz.CELL_AIM_OFFSET, aiming.getShot().target.y, EPS);
        assertTrue(aiming.getShot().fieldAngle < 0);
        assertEquals(aiming.getShot().distance,
                new Vector2d(50, 124).distanceTo(new Vector2d(59.25, 72 + BioBuzz.CELL_AIM_OFFSET)), EPS);
    }

    @Test
    public void readyOnlyWhenTheCellOnThisHalfIsUp() {
        Hive hive = new Hive(Alliance.RED);
        HiveAiming aiming = new HiveAiming(hive, new TargetSelector(), new ShotSolver());
        Pose bottom = new Pose(50, 20, 0);
        Pose top = new Pose(50, 124, 0);

        aiming.update(bottom, Pose.ZERO);
        assertTrue(aiming.isReady());
        assertEquals("READY", aiming.advice());

        aiming.update(top, Pose.ZERO);
        assertFalse(aiming.isReady());
        assertTrue(aiming.advice(), aiming.advice().contains("DOWN") && aiming.advice().contains("bottom half"));

        hive.tipped();
        aiming.update(top, Pose.ZERO);
        assertTrue(aiming.isReady());
        aiming.update(bottom, Pose.ZERO);
        assertFalse(aiming.isReady());
        assertTrue(aiming.advice(), aiming.advice().contains("top half"));

        aiming.trackHiveState = false;
        assertTrue(aiming.isReady());
        assertEquals(Hive.Cell.NEAR, aiming.scoringCell());
    }

    @Test
    public void autonomousShootingSpotsAreOnTheRightHalf() {
        for (Alliance alliance : Alliance.values()) {
            BioBuzzPaths paths = new BioBuzzPaths(alliance);
            Hive.Cell firstUp = Hive.startingUpCell(alliance);
            assertEquals(alliance + " first shot", firstUp, TargetSelector.halfOf(paths.firstShot().position()));
            assertEquals(alliance + " second shot", firstUp.other(), TargetSelector.halfOf(paths.secondShot().position()));

            Hive hive = new Hive(alliance);
            HiveAiming aiming = new HiveAiming(hive, new TargetSelector(), new ShotSolver());
            aiming.update(paths.firstShot(), Pose.ZERO);
            assertTrue(alliance + " first shot ready: " + aiming.advice(), aiming.isReady());
            hive.tipped();
            aiming.update(paths.secondShot(), Pose.ZERO);
            assertTrue(alliance + " second shot ready: " + aiming.advice(), aiming.isReady());
        }
    }

    @Test
    public void notInFrontNearTheSideOfTheHive() {
        HiveAiming aiming = new HiveAiming(new Hive(Alliance.RED), new TargetSelector(), new ShotSolver());
        aiming.update(new Pose(20, 60, 0), Pose.ZERO);
        assertFalse(aiming.isInFront());
        assertTrue(aiming.advice().startsWith("move in front"));
    }
}
