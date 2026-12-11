package com.baymax.baygo.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.follower.PathResult;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.sim.SimulatedMecanum;

import org.junit.Test;

import java.io.File;
import java.nio.file.Files;
import java.util.List;
import java.util.Map;

/** The follower's path results, the test log (numbered tests, changes, restore) and the precision report. */
public class TestLogTest {
    public static class Gains {
        public double p = 0.1;
        public double d = 0.01;
    }

    private static PathResult result(String name, int number, double offInches, double headingDegrees) {
        Pose target = new Pose(48, 24, 0);
        Pose pose = new Pose(48 + offInches, 24, Math.toRadians(-headingDegrees));
        return new PathResult(name, number, target, pose, Math.toRadians(headingDegrees), 1.5, PathResult.Ending.SETTLED, 3);
    }

    @Test
    public void theFollowerKeepsHowEveryChainEnded() {
        SimulatedMecanum robot = new SimulatedMecanum();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        follower.setStartingPose(new Pose(24, 24, 0));
        assertNull(follower.getLastPathResult());
        follower.followPath(follower.pathBuilder().lineTo(new Pose(60, 24, 0)).name("first shot").build());
        while (follower.isBusy() && robot.clock.seconds() < 10) {
            follower.update();
            robot.step(0.01);
        }
        assertEquals(1, follower.getPathResultCount());
        PathResult result = follower.getLastPathResult();
        assertEquals("first shot", result.name);
        assertEquals("first shot", result.label());
        assertEquals(PathResult.Ending.SETTLED, result.ending);
        assertTrue(result.toString(), result.positionError < 1);
        assertTrue(result.toString(), result.seconds > 0.5 && result.seconds < 5);

        // Blocked on the way: the chain is dropped and that is kept too.
        robot.blockX = 70;
        follower.followPath(follower.pathTo(new Pose(100, 24, 0)));
        while (follower.isBusy() && robot.clock.seconds() < 30) {
            follower.update();
            robot.step(0.01);
        }
        assertEquals(2, follower.getPathResultCount());
        PathResult blocked = follower.getLastPathResult();
        assertEquals(PathResult.Ending.STUCK, blocked.ending);
        assertEquals("path 2", blocked.label());
        assertTrue(blocked.positionError > 20);
        assertEquals(2, follower.getPathResults().size());
    }

    @Test
    public void everyRunWithPathsIsANumberedTestWithItsChanges() throws Exception {
        TuningRegistry registry = new TuningRegistry();
        Gains gains = new Gains();
        registry.addObject("Gains", "Config.GAINS", gains);
        TestLog log = new TestLog(registry);
        File folder = Files.createTempDirectory("baygo-tests").toFile();
        File file = new File(folder, "tests.json");
        log.setFile(file);

        log.startRun("Auto");
        assertEquals(1, log.currentNumber());
        log.record(result("first shot", 1, 1.2, 3));
        log.record(result("PARK", 2, 0.8, 1));
        log.endRun();

        // A run without paths (TeleOp only) is not a test.
        log.startRun("TeleOp");
        log.endRun();

        registry.set("Gains/p", "0.25");
        log.startRun("Auto");
        log.record(result("first shot", 3, 0.3, 0.5));
        log.record(result("PARK", 4, 0.1, 0.2));
        log.endRun();

        Map<String, Object> map = log.toMap();
        List<Map<String, Object>> tests = list(map.get("tests"));
        assertEquals(2, tests.size());
        Map<String, Object> second = tests.get(0);
        Map<String, Object> first = tests.get(1);
        assertEquals(2, ((Number) second.get("number")).intValue());
        assertEquals(1, ((Number) first.get("number")).intValue());
        assertEquals(1.0, ((Number) first.get("meanError")).doubleValue(), 1e-9);
        assertEquals(1.2, ((Number) first.get("worstError")).doubleValue(), 1e-9);
        assertEquals(Boolean.TRUE, second.get("best"));
        assertEquals(Boolean.FALSE, first.get("best"));
        List<Map<String, Object>> changes = list(second.get("changes"));
        assertEquals(1, changes.size());
        assertEquals("Gains/p", changes.get(0).get("id"));
        assertEquals("0.1", changes.get(0).get("from"));
        assertEquals("0.25", changes.get(0).get("to"));
        assertFalse(second.containsKey("values"));

        // Restore test 1: p goes back to the code value.
        assertEquals(1, log.restore(1));
        assertEquals(0.1, gains.p, 1e-12);
        log.note(2, "new wheels");

        // Kept in the file: a new log reads the same tests and goes on counting.
        TestLog again = new TestLog(registry);
        again.setFile(file);
        List<Map<String, Object>> read = list(again.toMap().get("tests"));
        assertEquals(2, read.size());
        assertEquals("new wheels", read.get(0).get("note"));
        again.startRun("Auto");
        assertEquals(3, again.currentNumber());
    }

    @Test
    public void thePrecisionReportJudgesEveryPointRunAfterRun() throws Exception {
        PrecisionReport report = new PrecisionReport();
        File file = new File(Files.createTempDirectory("baygo-precision").toFile(), "precision.json");
        report.setFile(file);
        for (int run = 1; run <= 3; run++) {
            report.startRun("BIOBUZZ Auto", run);
            report.record(result("to shot 1", 1, 0.4 * run, 1));
            report.record(result("PARK", 2, 2.5, 0.5));
            report.endRun();
        }
        // Tuning OpModes are not driving: left out.
        report.startRun("BAYGO 15 - Auto-Tune Follower", 4);
        report.record(result("path 1", 1, 9, 9));
        report.endRun();

        Map<String, Object> map = report.toMap();
        Map<String, Object> run = asMap(map.get("run"));
        assertEquals("BIOBUZZ Auto", run.get("opMode"));
        List<Map<String, Object>> rows = list(run.get("rows"));
        assertEquals(2, rows.size());
        // Last run: 1.2 in and 2.5 in off, both outside 1 in.
        assertEquals(Boolean.FALSE, rows.get(0).get("ok"));
        assertEquals(Boolean.FALSE, rows.get(1).get("ok"));
        List<Map<String, Object>> points = list(map.get("points"));
        assertEquals(2, points.size());
        Map<String, Object> shot = points.get(0);
        assertEquals("to shot 1", shot.get("name"));
        assertEquals(3, ((Number) shot.get("runs")).intValue());
        assertEquals(0.8, ((Number) shot.get("mean")).doubleValue(), 1e-9);
        assertEquals(2.0 / 3, ((Number) shot.get("inside")).doubleValue(), 1e-3);
        assertEquals(0.0, ((Number) points.get(1).get("inside")).doubleValue(), 1e-9);

        // A looser tolerance judges the same numbers again.
        report.settings.positionTolerance = 3;
        Map<String, Object> looser = report.toMap();
        assertEquals(1.0, ((Number) list(looser.get("points")).get(1).get("inside")).doubleValue(), 1e-9);

        PrecisionReport again = new PrecisionReport();
        again.setFile(file);
        assertEquals(2, list(again.toMap().get("points")).size());
        assertNotNull(asMap(again.toMap().get("run")).get("rows"));
    }

    @Test
    public void theDashboardFeedsBothFromTheFollower() {
        assertTrue(BaygoDashboard.start(0, true));
        SimulatedMecanum robot = new SimulatedMecanum();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        follower.setStartingPose(new Pose(24, 24, 0));
        String opMode = "Test log check " + System.nanoTime();
        BaygoDashboard.opModeChanged(opMode, "INIT");
        BaygoDashboard.opModeChanged(opMode, "RUNNING");
        int number = BaygoDashboard.testLog().currentNumber();
        follower.followPath(follower.pathBuilder().lineTo(new Pose(48, 24, 0)).name("check point").build());
        while (follower.isBusy() && robot.clock.seconds() < 10) {
            follower.update();
            robot.step(0.01);
            BaygoDashboard.showFollower(follower);
        }
        BaygoDashboard.showFollower(follower);
        BaygoDashboard.opModeChanged(opMode, "STOPPED");
        List<Map<String, Object>> tests = list(BaygoDashboard.testLog().toMap().get("tests"));
        Map<String, Object> newest = tests.get(0);
        assertEquals(opMode, newest.get("opMode"));
        assertEquals(number, ((Number) newest.get("number")).intValue());
        assertEquals(1, ((Number) newest.get("count")).intValue());
        Map<String, Object> run = asMap(BaygoDashboard.precision().toMap().get("run"));
        assertEquals(opMode, run.get("opMode"));
        assertEquals("check point", list(run.get("rows")).get(0).get("name"));
    }

    @SuppressWarnings("unchecked")
    private static List<Map<String, Object>> list(Object value) {
        return (List<Map<String, Object>>) value;
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> asMap(Object value) {
        return (Map<String, Object>) value;
    }
}
