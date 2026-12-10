package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.robot.SpotLock;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.DefenseBot;
import com.baymax.baygo.sim.PracticeSession;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

/** The laptop practice simulator runs the real TeleOp driving. */
public class PracticeTest {
    private static double[] buttons(int... pressed) {
        double[] values = new double[17];
        for (int index : pressed) {
            values[index] = 1;
        }
        return values;
    }

    @Test
    public void drivingShootingAndTips() {
        ShotSolver shot = new ShotSolver().speed(20, 2600).speed(40, 3000).speed(70, 3600);
        ShotReadiness readiness = new ShotReadiness();
        PracticeSession session = new PracticeSession(Alliance.RED, new FollowerConstants(), shot,
                new DriverControls(), 1.25, readiness);
        com.baymax.baygo.geometry.Pose start = session.getRobot().getPose();
        // Push the left stick forward (browser: up is negative) for a second.
        session.setInput(new double[] {0, -1, 0, 0}, buttons());
        for (int i = 0; i < 50; i++) {
            session.step(0.02);
        }
        session.setInput(new double[4], buttons());
        for (int i = 0; i < 30; i++) {
            session.step(0.02);
        }
        double moved = session.getRobot().getPose().distanceTo(start);
        assertTrue("drives with the left stick: " + moved, moved > 15);

        // A: drive to the shooting spot by itself; LB: flywheel on; then hold RT.
        session.setInput(new double[4], buttons(PracticeSession.A));
        session.step(0.02);
        session.setInput(new double[4], buttons());
        for (int i = 0; i < 250; i++) {
            session.step(0.02);
        }
        session.setInput(new double[4], buttons(PracticeSession.LB));
        session.step(0.02);
        session.setInput(new double[4], buttons(PracticeSession.RT));
        for (int i = 0; i < 200; i++) {
            session.step(0.02);
        }
        int shots = ((Number) session.hud().get("shots")).intValue();
        int tips = ((Number) session.hud().get("tips")).intValue();
        System.out.println("Practice: " + session.hud());
        assertEquals("all 3 pre-loads shot", 3, shots);
        assertEquals("3 balls tip the HIVE", 1, tips);
    }

    private static PracticeSession session(Alliance alliance, DriverControls controls) {
        return new PracticeSession(alliance, new FollowerConstants(),
                new ShotSolver().speed(20, 2600).speed(70, 3600), controls, 1.25, new ShotReadiness());
    }

    private static void run(PracticeSession session, int steps) {
        for (int i = 0; i < steps; i++) {
            session.step(0.02);
        }
    }

    @Test
    public void lbTapsTheFlywheelAndLbPlusASpotButtonTeachesTheSpot() {
        DriverControls controls = new DriverControls();
        PracticeSession session = session(Alliance.RED, controls);
        session.setInput(new double[4], buttons(PracticeSession.LB));
        session.step(0.02);
        assertEquals("not on the press", false, session.hud().get("spinning"));
        session.setInput(new double[4], buttons());
        session.step(0.02);
        assertEquals("on when LB is let go", true, session.hud().get("spinning"));

        session.setInput(new double[] {0, -1, 0, 0}, buttons());
        run(session, 40);
        session.setInput(new double[4], buttons());
        run(session, 40);
        Pose here = session.getRobot().getPose();
        session.setInput(new double[4], buttons(PracticeSession.LB));
        session.step(0.02);
        session.setInput(new double[4], buttons(PracticeSession.LB, PracticeSession.B));
        session.step(0.02);
        session.setInput(new double[4], buttons());
        session.step(0.02);
        System.out.println("Practice teach: " + session.hud().get("message") + " at " + here);
        assertEquals("teaching does not touch the flywheel", true, session.hud().get("spinning"));
        assertTrue(String.valueOf(session.hud().get("message")).startsWith("spot 2 taught here"));
        assertEquals(SpotLock.Spot.FIXED, controls.lock.slot2.spot);
        assertEquals(here.x, controls.lock.slot2.x, 0.1);
        assertEquals(here.y, controls.lock.slot2.y, 0.1);
        assertFalse("and does not drive anywhere", session.getRobot().getSpotLock().isActive());
    }

    @Test
    public void defenseRobotPushesButALockedRobotHoldsItsSpot() {
        PracticeSession idle = session(Alliance.RED, new DriverControls());
        idle.setDefense(true);
        Pose start = idle.getRobot().getPose();
        double pushedFurthest = 0;
        for (int i = 0; i < 750; i++) {
            idle.step(0.02);
            pushedFurthest = Math.max(pushedFurthest, idle.getRobot().getPose().distanceTo(start));
            assertOnTheFieldAndOutOfTheHive(idle.getDefense());
        }
        assertTrue("the defender reaches and shoves a robot nobody drives: " + pushedFurthest, pushedFurthest > 10);

        for (Alliance alliance : Alliance.values()) {
            PracticeSession locked = session(alliance, new DriverControls());
            locked.setDefense(true);
            locked.setInput(new double[4], buttons(PracticeSession.A));
            locked.step(0.02);
            locked.setInput(new double[4], buttons());
            for (int i = 0; i < 1500; i++) {
                locked.step(0.02);
                assertOnTheFieldAndOutOfTheHive(locked.getDefense());
            }
            DefenseBot defense = locked.getDefense();
            System.out.printf("Defense vs spot lock (%s): %d pushes, pushed off at most %.2f in%n", alliance,
                    defense.getPushes(), locked.getWorstPushedOff());
            assertTrue("it came several times: " + defense.getPushes(), defense.getPushes() >= 3);
            assertEquals("LOCKED", locked.hud().get("lock"));
            assertTrue("the lock held: " + locked.getWorstPushedOff(), locked.getWorstPushedOff() < 1.5);
        }

        idle.setDefense(false);
        assertEquals("OFF", idle.hud().get("defense"));
    }

    private static void assertOnTheFieldAndOutOfTheHive(DefenseBot defense) {
        Pose pose = defense.getPose();
        double half = defense.halfSize;
        assertTrue("inside the field: " + pose, pose.x >= half - 1e-6 && pose.x <= 144 - half + 1e-6
                && pose.y >= half - 1e-6 && pose.y <= 144 - half + 1e-6);
        boolean overlapsFrame = pose.x + half > BioBuzz.CENTER - BioBuzz.FRAME_HALF_X + 1e-6
                && pose.x - half < BioBuzz.CENTER + BioBuzz.FRAME_HALF_X - 1e-6
                && pose.y + half > BioBuzz.CENTER - BioBuzz.FRAME_HALF_Y + 1e-6
                && pose.y - half < BioBuzz.CENTER + BioBuzz.FRAME_HALF_Y - 1e-6;
        assertFalse("out of the HIVE frame: " + pose, overlapsFrame);
    }
}
