package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.dashboard.Leaderboard;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.PracticeChallenge;
import com.baymax.baygo.sim.PracticeRunner;
import com.baymax.baygo.sim.PracticeSession;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.util.List;
import java.util.Map;

/** Driver challenges on the Practice tab and their leaderboards. */
public class PracticeChallengeTest {
    private static double[] buttons(int... pressed) {
        double[] values = new double[17];
        for (int index : pressed) {
            values[index] = 1;
        }
        return values;
    }

    private static PracticeSession session(PracticeChallenge.Kind kind) {
        PracticeSession session = new PracticeSession(Alliance.RED, new FollowerConstants(),
                new ShotSolver().speed(20, 2600).speed(40, 3000).speed(70, 3600), new DriverControls(), 1.25,
                new ShotReadiness());
        session.setChallenge(kind);
        return session;
    }

    private static void press(PracticeSession session, int button) {
        session.setInput(new double[4], buttons(button));
        session.step(0.02);
        session.setInput(new double[4], buttons());
        session.step(0.02);
    }

    /** Steps until the challenge ends; returns the seconds it took. */
    private static double runToEnd(PracticeSession session) {
        for (int i = 0; i < 10000 && !session.isFinished(); i++) {
            session.step(0.02);
        }
        assertTrue("the challenge ended", session.isFinished());
        return session.getTime();
    }

    @Test
    public void parkEndsWhenTheRobotStopsOnItsParkSpot() {
        PracticeSession session = session(PracticeChallenge.Kind.PARK);
        press(session, PracticeSession.B);   // B: drive to PARK by itself and lock there
        runToEnd(session);
        PracticeChallenge challenge = session.getChallenge();
        System.out.println("Park challenge: " + challenge.summary());
        assertTrue("parked in time: " + challenge.summary(), challenge.getResult() > 0.5 && challenge.getResult() < 30);
        assertTrue(challenge.summary().startsWith("Park: "));
        assertTrue(session.getRobot().getPose().distanceTo(session.getRobot().parkSpot()) <= PracticeChallenge.PARK_DISTANCE);
        // The spot lock names its path after the spot, so the test log and the precision report keep spots apart.
        System.out.println("Park path results: " + session.getRobot().getFollower().getPathResults());
        for (com.baymax.baygo.follower.PathResult result : session.getRobot().getFollower().getPathResults()) {
            assertEquals("PARK", result.label());
        }
    }

    @Test
    public void scoreThreeTimesTheThreeShots() {
        PracticeSession session = session(PracticeChallenge.Kind.SCORE_3);
        press(session, PracticeSession.A);    // the shooting spot
        press(session, PracticeSession.LB);   // flywheel on
        session.setInput(new double[4], buttons(PracticeSession.RT));
        double seconds = runToEnd(session);
        PracticeChallenge challenge = session.getChallenge();
        System.out.println("Score 3 challenge: " + challenge.summary());
        assertEquals(3, ((Number) session.hud().get("scored")).intValue());
        assertEquals(seconds, challenge.getResult(), 1e-9);
        assertTrue(challenge.getResult() < 60);
        assertEquals("the tile shows the result", challenge.getKind().format(challenge.getResult()), challenge.getProgress());
    }

    @Test
    public void loadAndScoreStartsEmptyAndHoldHasItsDefender() {
        PracticeSession empty = session(PracticeChallenge.Kind.LOAD_AND_SCORE);
        assertEquals(0, ((Number) empty.hud().get("loaded")).intValue());

        PracticeSession hold = session(PracticeChallenge.Kind.HOLD);
        assertNotNull("HOLD always has the defense robot", hold.getDefense());
        press(hold, PracticeSession.A);   // drive to the shooting spot and lock: the lock holds it
        runToEnd(hold);
        PracticeChallenge challenge = hold.getChallenge();
        System.out.println("Hold challenge: " + challenge.summary() + ", pushed off " + hold.getWorstPushedOff() + " in");
        assertEquals(30, hold.getTime(), 0.05);
        assertTrue("held most of the 30 s: " + challenge.summary(), challenge.getResult() > 20);
        assertEquals("pushing back on a locked spot is not wheel slip", 0, hold.getRobot().getSlipDetector().getEpisodes());
    }

    @Test
    public void timeRunsOutWithoutAResult() {
        PracticeSession session = session(PracticeChallenge.Kind.SCORE_3);
        runToEnd(session);
        PracticeChallenge challenge = session.getChallenge();
        assertEquals(60, session.getTime(), 0.05);
        assertTrue(Double.isNaN(challenge.getResult()));
        assertEquals("Score 3: time ran out", challenge.summary());
        session.step(0.02);
        assertEquals("the clock stops at the end", 60, session.getTime(), 0.05);

        assertEquals(PracticeChallenge.Kind.SPRINT, PracticeChallenge.Kind.parse("sprint"));
        assertEquals(PracticeChallenge.Kind.FREE, PracticeChallenge.Kind.parse("nonsense"));
        assertEquals("7.4 s", PracticeChallenge.Kind.SCORE_3.format(7.43));
        assertEquals("5 balls", PracticeChallenge.Kind.SPRINT.format(5));
        assertEquals("1st", PracticeRunner.ordinal(1));
        assertEquals("2nd", PracticeRunner.ordinal(2));
        assertEquals("3rd", PracticeRunner.ordinal(3));
        assertEquals("11th", PracticeRunner.ordinal(11));
        assertEquals("22nd", PracticeRunner.ordinal(22));
    }

    @Test
    public void leaderboardsKeepTheBestTenOnTheLaptop() throws IOException {
        File file = File.createTempFile("baygo-challenges", ".json");
        assertTrue(file.delete());
        try {
            Leaderboard boards = new Leaderboard();
            boards.setFile(file);
            assertEquals(1, boards.add("SCORE_3", true, "Ali", 9.0, "RED"));
            assertEquals(1, boards.add("SCORE_3", true, "Sara", 7.5, "BLUE"));
            assertEquals(2, boards.add("SCORE_3", true, " \u0007Omar ", 8.2, "RED"));
            assertEquals("more balls is better", 1, boards.add("SPRINT", false, "Ali", 6, "RED"));
            assertEquals(1, boards.add("SPRINT", false, "Sara", 7, "RED"));

            Leaderboard reloaded = new Leaderboard();
            reloaded.setFile(file);
            List<Map<String, Object>> score = reloaded.board("SCORE_3");
            assertEquals(3, score.size());
            assertEquals("Sara", score.get(0).get("driver"));
            assertEquals("Omar", score.get(1).get("driver"));
            assertEquals(9.0, ((Number) score.get(2).get("result")).doubleValue(), 1e-9);
            assertEquals("Sara", reloaded.board("SPRINT").get(0).get("driver"));

            for (int i = 0; i < 10; i++) {
                reloaded.add("SCORE_3", true, "Fast " + i, 5 + i * 0.1, "RED");
            }
            assertEquals(Leaderboard.KEEP, reloaded.board("SCORE_3").size());
            assertEquals("too slow for the top 10", 0, reloaded.add("SCORE_3", true, "Slow", 30, "RED"));
            reloaded.clear("SCORE_3");
            assertTrue(reloaded.board("SCORE_3").isEmpty());
            assertFalse(reloaded.board("SPRINT").isEmpty());

            assertEquals("Driver", Leaderboard.cleanName("   "));
            assertEquals(20, Leaderboard.cleanName("A very long driver name indeed").length());
        } finally {
            file.delete();
        }
    }
}
