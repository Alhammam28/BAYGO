package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.season.biobuzz.AutoTiming;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Routine;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Step;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator.Plan;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoSimulator.Volley;
import com.baymax.baygo.season.biobuzz.BioBuzzPaths;
import com.baymax.baygo.season.biobuzz.BioBuzzPlanner;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** The Auto Planner runs the real auto steps on the real follower and checks them together. */
public class PlannerTest {
    private static BioBuzzAutoSimulator.Settings settings() {
        BioBuzzAutoSimulator.Settings settings = new BioBuzzAutoSimulator.Settings();
        settings.follower = new FollowerConstants().brakingDeceleration(90);
        return settings;
    }

    @Test
    public void cycleStepsMatchTheAuto() {
        BioBuzzPaths paths = new BioBuzzPaths(Alliance.RED);
        List<Step> steps = BioBuzzAutoPlan.steps(Routine.CYCLE, paths, StartPosition.CELL_SIDE, new AutoTiming());
        StringBuilder kinds = new StringBuilder();
        for (Step step : steps) {
            kinds.append(step.kind.name().charAt(0));
        }
        // spin, drive, shoot, intake, drive, pickup, drive, intake off, wait, hive tipped, shoot, spin down, drive
        assertEquals("SDSIDPDIWHSSD", kinds.toString());
        assertEquals(0, paths.parkHiveSlot().distanceTo(BioBuzzAutoPlan.parkPose(Routine.CYCLE, paths)), 1e-9);
        assertEquals(0, paths.parkCornerSlot().distanceTo(BioBuzzAutoPlan.parkPose(Routine.SUPPORT, paths)), 1e-9);
        assertEquals(0, paths.park().distanceTo(BioBuzzAutoPlan.parkPose(Routine.FULL, paths)), 1e-9);
    }

    @Test
    public void cyclePlusSupportGivesThreeTipsAndBothPark() {
        for (Alliance alliance : Alliance.values()) {
            Plan plan = BioBuzzAutoSimulator.plan(alliance, Routine.CYCLE, StartPosition.CELL_SIDE,
                    Routine.SUPPORT, StartPosition.OTHER_SIDE, settings());
            assertEquals(alliance + " warnings: " + plan.warnings, 0, plan.warnings.size());
            assertEquals(3, plan.tips.size());
            for (Volley volley : plan.volleys) {
                assertTrue(volley.label + " valid", volley.valid);
            }
            assertTrue(plan.robots.get(0).parked);
            assertTrue(plan.robots.get(1).parked);
            assertTrue(plan.robots.get(0).finishTime < 26);
            assertEquals(3 * 20 + 2 * 3 + 2 * 5, plan.totalPoints());
            System.out.printf("%s CYCLE + SUPPORT: TIPs at %s, done at %.1f s and %.1f s, %d points%n",
                    alliance, plan.tips, plan.robots.get(0).finishTime, plan.robots.get(1).finishTime, plan.totalPoints());
        }
    }

    @Test
    public void cycleAloneShootsAtADownCell() {
        Plan plan = BioBuzzAutoSimulator.plan(Alliance.RED, Routine.CYCLE, StartPosition.CELL_SIDE, null, null, settings());
        assertEquals(1, plan.tips.size());
        assertFalse(plan.volleys.get(1).valid);
        StringBuilder all = new StringBuilder();
        for (String warning : plan.warnings) {
            all.append(warning).append('\n');
        }
        assertTrue(all.toString(), all.toString().contains("DOWN"));
        assertTrue(all.toString(), all.toString().contains("made for two robots"));
    }

    @Test
    public void fullAloneTipsTwiceAndParksFromEveryStart() {
        for (Alliance alliance : Alliance.values()) {
            for (StartPosition start : StartPosition.values()) {
                Plan plan = BioBuzzAutoSimulator.plan(alliance, Routine.FULL, start, null, null, settings());
                assertEquals(alliance + " " + start + ": " + plan.warnings, 2, plan.tips.size());
                assertTrue(alliance + " " + start + " parks", plan.robots.get(0).parked);
                assertTrue(Double.isNaN(plan.robots.get(0).crossTime));
            }
        }
    }

    @Test
    public void shortParkReserveIsReported() {
        BioBuzzAutoSimulator.Settings settings = settings();
        settings.timing.partnerRaisesCellTime = 27;
        Plan plan = BioBuzzAutoSimulator.plan(Alliance.RED, Routine.CYCLE, StartPosition.CELL_SIDE,
                Routine.SUPPORT, StartPosition.OTHER_SIDE, settings);
        assertTrue(plan.robots.get(0).parkSafetyUsed);
        assertTrue(plan.robots.get(0).parked);
        assertTrue(plan.warnings.toString(), plan.warnings.toString().contains("park safety"));
    }

    @Test
    public void robotsTouchWithRealFootprints() {
        double half = BioBuzz.ROBOT_HALF_SIZE;
        double[] square = {0, 0, 0, 0};
        assertTrue("side by side, 17.9 in apart", BioBuzzAutoSimulator.robotsOverlap(square, new double[] {0, 17.9, 0, 0}, half));
        assertFalse("side by side, 18.1 in apart", BioBuzzAutoSimulator.robotsOverlap(square, new double[] {0, 18.1, 0, 0}, half));
        double diamond = Math.toRadians(45);
        // A corner of a 45 degree robot reaches 9 * sqrt(2) = 12.7 in from its center.
        assertTrue("corner into a side", BioBuzzAutoSimulator.robotsOverlap(square, new double[] {0, 21, 0, diamond}, half));
        assertFalse("corner just short", BioBuzzAutoSimulator.robotsOverlap(square, new double[] {0, 22, 0, diamond}, half));
        assertFalse("far apart", BioBuzzAutoSimulator.robotsOverlap(square, new double[] {0, 30, 30, diamond}, half));

        // Two FULL robots use the same spots: the planner must see them meet.
        Plan plan = BioBuzzAutoSimulator.plan(Alliance.RED, Routine.FULL, StartPosition.ALLIANCE_WALL,
                Routine.FULL, StartPosition.CELL_SIDE, settings());
        assertFalse(plan.contacts.isEmpty());
        assertTrue(plan.warnings.toString(), plan.warnings.toString().contains("The robots touch at"));
        BioBuzzAutoSimulator.Contact first = plan.contacts.get(0);
        assertTrue(first.end >= first.start);
    }

    @Test
    public void plannerJsonAndDraggingSpots() {
        double wallX = BioBuzz.SPOTS.wallFlowerX;
        double wallY = BioBuzz.SPOTS.wallFlowerY;
        DriverControls controls = new DriverControls();
        BioBuzzPlanner planner = new BioBuzzPlanner(new FollowerConstants(), controls, new AutoTiming());
        Map<String, String> choices = new HashMap<>(planner.defaults());
        try {
            String json = planner.plan(choices);
            assertTrue(json.contains("\"robots\":[{\"name\":\"BAYMAX\",\"routine\":\"CYCLE\""));
            assertTrue(json.contains("\"id\":\"wallFlower\""));
            assertTrue(json.contains("\"samples\":[[0,"));
            assertTrue(json.contains("\"contacts\":[]"));

            assertTrue(planner.moveSpot("wallFlower", 24, 52, choices));
            assertEquals(24, BioBuzz.SPOTS.wallFlowerX, 1e-9);
            assertEquals(52, BioBuzz.SPOTS.wallFlowerY, 1e-9);

            choices.put("alliance", "BLUE");
            assertTrue(planner.moveSpot("wallFlower", 144 - 22, 144 - 50, choices));
            assertEquals("blue drags are stored in red coordinates", 22, BioBuzz.SPOTS.wallFlowerX, 1e-9);
            assertEquals(50, BioBuzz.SPOTS.wallFlowerY, 1e-9);

            choices.put("alliance", "RED");
            BioBuzzPaths paths = new BioBuzzPaths(Alliance.RED, 36, 9);
            assertTrue(planner.moveSpot("shot1", paths.firstShot().x - 3, paths.firstShot().y - 4, choices));
            assertEquals(40, controls.shotDistance, 1e-9);
            assertEquals(12, controls.shotSideways, 1e-9);
            assertFalse(planner.moveSpot("nothing", 0, 0, choices));
        } finally {
            BioBuzz.SPOTS.wallFlowerX = wallX;
            BioBuzz.SPOTS.wallFlowerY = wallY;
        }
    }
}
