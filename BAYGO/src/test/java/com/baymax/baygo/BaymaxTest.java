package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.baymax.CareChip;
import com.baymax.baygo.baymax.CareReport;
import com.baymax.baygo.baymax.FistBump;
import com.baymax.baygo.baymax.PainScale;
import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.robot.DriverCommand;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.robot.SpotLock;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.util.Alliance;

import org.junit.AfterClass;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/** BAYMAX: the pain scale, Ows, low battery care, the chips, the stance, the new angle and the fist bump. */
public class BaymaxTest {
    private static final double DT = 0.02;

    @AfterClass
    public static void stopDashboard() {
        BaygoDashboard.stop();
    }

    /** A simulated R2 with the real BaygoRobot TeleOp driving. */
    private static final class Rig {
        final SimulatedMecanum robot = new SimulatedMecanum();
        final FollowerConstants constants = new FollowerConstants();
        final DriverControls controls = new DriverControls();
        final Follower follower;
        final BaygoRobot baygo;

        Rig(Pose start) {
            SimModel.DEFAULT.applyTo(robot, constants);
            robot.strafeMultiplier = 1.25;
            follower = new Follower(robot, robot, constants, robot.clock);
            baygo = new BaygoRobot(follower, Alliance.RED, new ShotSolver(), controls);
            baygo.setStartingPose(start);
            baygo.startTeleOp();
        }

        DriverCommand loop(double forward, double left, double turn, boolean toggleChip) {
            DriverCommand command = new DriverCommand();
            command.forward = forward;
            command.left = left;
            command.turn = turn;
            command.toggleChip = toggleChip;
            baygo.update();
            baygo.drive(command);
            robot.step(DT);
            return command;
        }

        void run(double seconds, double forward, double left, double turn) {
            for (double t = 0; t < seconds; t += DT) {
                loop(forward, left, turn, false);
            }
        }

        double speed() {
            Pose velocity = robot.getVelocity();
            return Math.hypot(velocity.x, velocity.y);
        }
    }

    @Test
    public void painScaleSpeaksPlainly() {
        assertEquals("no pain", PainScale.describe(0));
        assertEquals("worst pain", PainScale.describe(10));
        assertEquals("[###-------]", PainScale.bar(3));
        assertEquals(10, PainScale.clamp(14));
        assertEquals(0, PainScale.clamp(-2));
        assertEquals("#22c55e", PainScale.color(0));
        assertEquals("#ef4444", PainScale.color(9));
    }

    @Test
    public void theRobotsPainIsItsWorstFinding() {
        CareReport report = new CareReport(0)
                .add("Intake", 2, "rubbing", "check it")
                .add("Odometry", 7, "lost", "check the cable")
                .add("Nothing", 0, "fine", "");
        assertEquals(7, report.getPain());
        assertEquals(2, report.getFindings().size());
        assertEquals("Odometry", report.worst().part);
        assertTrue(report.summary(), report.summary().startsWith("pain 7/10"));
        assertTrue(new CareReport(0).isHealthy());
        assertNull(new CareReport(0).worst());
    }

    @Test
    public void scanFindsAMissingStartPoseAndOwsAreCaredFor() {
        SimulatedMecanum robot = new SimulatedMecanum();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        BaygoRobot baygo = new BaygoRobot(follower, Alliance.RED, new ShotSolver(), new DriverControls());
        baygo.update();
        CareReport report = baygo.baymax().scan();
        CareReport.Finding odometry = report.find("Odometry");
        assertNotNull("no start pose is a finding", odometry);
        assertTrue(odometry.diagnosis, odometry.diagnosis.contains("start pose"));
        assertEquals(3, report.getPain());

        baygo.setStartingPose(Pose.degrees(30, 30, 0));
        robot.step(DT);
        baygo.update();
        assertTrue("healthy once the start pose is set: " + baygo.baymax().scan().lines(), baygo.baymax().scan().isHealthy());

        // A jam counter: every jam is an Ow, and it hurts for a while.
        final int[] jams = {0};
        baygo.baymax().watchCount("Intake", new Baymax.Counter() {
            @Override
            public int count() {
                return jams[0];
            }
        }, "stuck (jam)", "Look for a ball caught sideways");
        jams[0]++;
        robot.step(DT);
        baygo.update();
        assertTrue(baygo.baymax().justSaidOw());
        assertEquals(1, baygo.baymax().getOwCount());
        robot.step(0.1);
        jams[0] += 2;
        baygo.update();
        CareReport hurt = baygo.baymax().scan();
        CareReport.Finding intake = hurt.find("Intake");
        assertNotNull(intake);
        assertTrue(intake.diagnosis, intake.diagnosis.startsWith("Ow x2:"));
        assertTrue(hurt.getPain() >= 3);

        // "I am satisfied with my care": the Ows stop counting, a healthy robot fist bumps.
        assertEquals(Baymax.FIST_BUMP, baygo.baymax().satisfied());
        assertTrue(baygo.baymax().getReport().isHealthy());
        assertEquals(1, baygo.baymax().getFistBumps());
    }

    @Test
    public void lowBatteryCareHoldsPowerBackThenRecoversSlowly() {
        ManualClock clock = new ManualClock();
        Baymax baymax = new Baymax(clock);
        final double[] volts = {12.6};
        baymax.setBattery(new Baymax.Battery() {
            @Override
            public double volts() {
                return volts[0];
            }
        });
        baymax.update();
        assertEquals(1, baymax.getPowerScale(), 1e-9);
        volts[0] = 8.5;
        clock.advance(0.02);
        baymax.update();
        assertEquals("half a volt under 9 V: 80 %", 0.8, baymax.getPowerScale(), 1e-9);
        assertTrue(baymax.isLowBattery());
        assertEquals("one Ow for the low battery", 1, baymax.getOwCount());
        assertEquals("Battery", baymax.getLastOw().part);
        volts[0] = 7.0;
        clock.advance(0.02);
        baymax.update();
        assertEquals("never below tiredPower", 0.6, baymax.getPowerScale(), 1e-9);
        volts[0] = 12.0;
        for (int i = 0; i < 10; i++) {
            clock.advance(0.1);
            baymax.update();
        }
        assertEquals("comes back at 0.25 per second", 0.85, baymax.getPowerScale(), 1e-6);
        for (int i = 0; i < 10; i++) {
            clock.advance(0.1);
            baymax.update();
        }
        assertEquals(1, baymax.getPowerScale(), 1e-9);
        assertFalse(baymax.isLowBattery());
        baymax.getSettings().lowBatteryCare = false;
        volts[0] = 8;
        clock.advance(0.02);
        baymax.update();
        assertEquals("care off", 1, baymax.getPowerScale(), 1e-9);
    }

    @Test
    public void karateChipPushesHarderAtHalfStick() {
        Rig healthcare = new Rig(Pose.degrees(30, 30, 0));
        healthcare.run(1.0, 0.5, 0, 0);
        double healthcareSpeed = healthcare.speed();

        Rig karate = new Rig(Pose.degrees(30, 30, 0));
        DriverCommand swap = karate.loop(0, 0, 0, true);
        assertEquals(CareChip.KARATE, karate.baygo.getChip());
        assertEquals("two sharp hits", 2, swap.chipRumble);
        karate.run(1.0, 0.5, 0, 0);
        double karateSpeed = karate.speed();
        System.out.printf("half stick: healthcare %.1f in/s, karate %.1f in/s%n", healthcareSpeed, karateSpeed);
        assertTrue(karateSpeed > 1.5 * healthcareSpeed);

        DriverCommand back = karate.loop(0, 0, 0, true);
        assertEquals(CareChip.HEALTHCARE, karate.baygo.getChip());
        assertEquals("one soft hum", 1, back.chipRumble);
    }

    @Test
    public void karateStancePlantsTheRobotAndAStickFreesIt() {
        // HEALTHCARE: a defender pushes a robot whose driver let go; it slides away.
        Rig healthcare = new Rig(Pose.degrees(40, 30, 0));
        healthcare.run(0.8, 0, 0, 0);
        Pose before = healthcare.baygo.getPose();
        healthcare.robot.externalPush = new Vector2d(0, 0.35);
        healthcare.run(1.5, 0, 0, 0);
        healthcare.robot.externalPush = Vector2d.ZERO;
        double healthcareDrift = healthcare.baygo.getPose().distanceTo(before);

        // KARATE: let go of the sticks and the stance plants it; the same push barely moves it.
        Rig karate = new Rig(Pose.degrees(40, 30, 0));
        karate.loop(0, 0, 0, true);
        karate.run(0.5, 0.6, 0, 0);
        assertFalse("no stance while driving", karate.baygo.isInStance());
        for (double t = 0; t < 2 && !karate.baygo.isInStance(); t += DT) {
            karate.loop(0, 0, 0, false);
        }
        assertTrue("stance after letting go", karate.baygo.isInStance());
        karate.run(0.5, 0, 0, 0);
        Pose planted = karate.baygo.getPose();
        karate.robot.externalPush = new Vector2d(0, 0.35);
        karate.run(1.5, 0, 0, 0);
        karate.robot.externalPush = Vector2d.ZERO;
        karate.run(0.8, 0, 0, 0);
        double karateDrift = karate.baygo.getPose().distanceTo(planted);
        System.out.printf("pushed for 1.5 s: healthcare drifted %.1f in, karate stance ended %.2f in off%n",
                healthcareDrift, karateDrift);
        assertTrue(healthcareDrift > 8);
        assertTrue(karateDrift < 1.5);

        // A stick frees it at once.
        karate.loop(0.6, 0, 0, false);
        assertFalse(karate.baygo.isInStance());
        karate.run(0.5, 0.6, 0, 0);
        assertTrue(karate.baygo.getPose().distanceTo(planted) > 5);
    }

    @Test
    public void karateStancePlantsARobotThatIsBeingPushed() {
        Rig rig = new Rig(Pose.degrees(40, 30, 0));
        rig.loop(0, 0, 0, true);
        rig.robot.externalPush = new Vector2d(0, 0.35);   // a defender pushes before and after the driver lets go
        rig.run(0.6, 0.5, 0, 0);
        assertFalse(rig.baygo.isInStance());
        double t = 0;
        while (t < 2 && !rig.baygo.isInStance()) {
            rig.loop(0, 0, 0, false);
            t += DT;
        }
        assertTrue("planted while pushed", rig.baygo.isInStance());
        assertTrue("within a second: " + t, t < 1.0);
        Pose planted = rig.baygo.getSpotLock().getTarget();
        rig.run(2, 0, 0, 0);
        double off = rig.baygo.getPose().distanceTo(planted);
        System.out.printf("pushed the whole time: planted after %.2f s, %.2f in off the stance after 2 s%n", t, off);
        assertTrue(off < 2);
    }

    @Test
    public void newAngleGoesAroundTheRobotInTheWay() {
        double[] withNewAngle = blockedRun(true);
        double[] sameWay = blockedRun(false);
        System.out.printf("robot in the way: new angle locked on the spot after %.1f s (%.0f new angles); "
                + "same way still %.0f in short after 12 s%n", withNewAngle[0], withNewAngle[2], sameWay[1]);
        assertTrue("new angle reaches the spot", withNewAngle[1] < 0.5);
        assertTrue(withNewAngle[2] >= 1);
        assertTrue("the same way stays blocked", sameWay[1] > 10);
    }

    /** {seconds until locked on the spot, final distance to it, new angles tried}. */
    private static double[] blockedRun(boolean newAngle) {
        SimulatedMecanum robot = new SimulatedMecanum();
        FollowerConstants constants = new FollowerConstants();
        SimModel.DEFAULT.applyTo(robot, constants);
        robot.strafeMultiplier = 1.25;
        constants.stuckTimeout = 0.5;
        Follower follower = new Follower(robot, robot, constants, robot.clock);
        follower.setStartingPose(Pose.degrees(16, 72, 0));
        SpotLock.Settings settings = new SpotLock.Settings();
        settings.avoidHive = false;
        settings.retryAfter = 0.5;
        settings.newAngle = newAngle;
        SpotLock lock = new SpotLock(follower, settings);
        robot.addObstacle(41, 63, 59, 81);   // a robot parked in the way
        Pose spot = Pose.degrees(100, 72, 0);
        lock.goTo(-1, spot);
        double t = 0;
        double lockedAt = Double.NaN;
        while (t < 12) {
            follower.update();
            lock.update();
            robot.step(DT);
            t += DT;
            if (Double.isNaN(lockedAt) && lock.isLocked() && follower.getPose().distanceTo(spot) < 1) {
                lockedAt = t;
            }
        }
        return new double[] {lockedAt, follower.getPose().distanceTo(spot), lock.getNewAngles()};
    }

    @Test
    public void newAngleKeepsClearOfTheHiveAndTheWalls() {
        // Blocked in the lane between the wall and the HIVE: no new angle fits through the frame or the wall.
        Rig rig = new Rig(Pose.degrees(16, 26, 0));
        rig.constants.stuckTimeout = 0.5;
        rig.controls.lock.avoidHive = true;
        rig.controls.lock.retryAfter = 0.5;
        rig.robot.addObstacle(41, 17, 59, 35);
        rig.robot.fieldSize = BioBuzz.FIELD_SIZE;
        rig.baygo.goToAndLock(Pose.degrees(110, 26, 0));
        for (double t = 0; t < 6; t += DT) {
            rig.loop(0, 0, 0, false);
            PathChain chain = rig.follower.getCurrentChain();
            if (chain != null && rig.follower.isBusy()) {
                assertTrue("never through the HIVE frame", BioBuzz.minimumFrameClearance(chain) >= BioBuzz.ROBOT_RADIUS - 1);
            }
        }
        assertTrue("noticed the block", rig.baygo.baymax().getOwCount() >= 1);
    }

    @Test
    public void parkedAndLockedFistBumps() {
        Rig rig = new Rig(BioBuzz.forAlliance(Pose.degrees(30, 100, 90), Alliance.RED));
        DriverCommand press = new DriverCommand();
        press.spot = 1;   // B: PARK
        rig.baygo.update();
        rig.baygo.drive(press);
        rig.robot.step(DT);
        boolean bumped = false;
        for (double t = 0; t < 6 && !bumped; t += DT) {
            DriverCommand command = rig.loop(0, 0, 0, false);
            bumped = command.fistBump;
            assertEquals("no plain lock rumble on PARK", 0, command.lockRumble);
        }
        assertTrue("fist bump when parked", bumped);
        assertEquals(1, rig.baygo.baymax().getFistBumps());
    }

    @Test
    public void fistBumpIsABumpThenFiveFadingWiggles() {
        double[][] steps = FistBump.pattern();
        assertEquals(12, steps.length);
        assertEquals("the bump: both motors full", 1.0, steps[0][0], 1e-12);
        assertEquals(1.0, steps[0][1], 1e-12);
        double total = 0;
        for (double[] step : steps) {
            total += step[2];
        }
        assertEquals(FistBump.durationMs(), total, 1e-9);
        assertTrue("left first", steps[2][0] > 0 && steps[2][1] == 0);
        assertTrue("then right", steps[4][1] > 0 && steps[4][0] == 0);
        assertTrue("fading", steps[10][0] < steps[2][0]);
    }

    @Test
    public void dashboardShowsTheCareAndAnswersScanAndSatisfied() throws Exception {
        assertTrue(BaygoDashboard.start(0, true));
        String base = "http://127.0.0.1:" + BaygoDashboard.getPort();
        BaygoDashboard.opModeChanged("BAYMAX test", "INIT");
        Rig rig = new Rig(Pose.degrees(30, 30, 0));
        rig.run(0.1, 0, 0, 0);
        String packet = request("GET", base + "/api/telemetry", null);
        assertTrue(packet, packet.contains("\"care\":{\"pain\":0"));
        assertTrue(packet.contains("\"chip\":\"HEALTHCARE\""));
        assertTrue(packet.contains("\"fistBumps\":"));

        String reply = request("POST", base + "/api/baymax/scan", "");
        assertTrue(reply, reply.contains("\"patient\":true"));
        int scans = rig.baygo.baymax().getScans();
        rig.run(0.04, 0, 0, 0);
        assertEquals("scanned on the next loop", scans + 1, rig.baygo.baymax().getScans());

        rig.baygo.baymax().ow("Intake", "stuck (jam)", "");
        rig.run(0.04, 0, 0, 0);
        assertTrue(request("GET", base + "/api/telemetry", null).contains("\"what\":\"stuck (jam)\""));
        assertTrue(rig.baygo.baymax().getPain() >= 3);
        request("POST", base + "/api/baymax/satisfied", "");
        rig.run(0.04, 0, 0, 0);
        assertEquals("satisfied: the Ow no longer hurts", 0, rig.baygo.baymax().getPain());
        assertEquals(1, rig.baygo.baymax().getFistBumps());
        String cared = request("GET", base + "/api/telemetry", null);
        assertTrue(cared, cared.contains("\"cared\":true"));
        BaygoDashboard.opModeChanged("BAYMAX test", "STOPPED");
    }

    private static String request(String method, String url, String form) throws IOException {
        HttpURLConnection connection = (HttpURLConnection) new URL(url).openConnection();
        connection.setRequestMethod(method);
        connection.setConnectTimeout(3000);
        connection.setReadTimeout(3000);
        if (form != null) {
            connection.setDoOutput(true);
            connection.setRequestProperty("Content-Type", "application/x-www-form-urlencoded");
            try (OutputStream output = connection.getOutputStream()) {
                output.write(form.getBytes(StandardCharsets.UTF_8));
            }
        }
        int status = connection.getResponseCode();
        InputStream input = status < 400 ? connection.getInputStream() : connection.getErrorStream();
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        if (input != null) {
            byte[] buffer = new byte[8192];
            int count;
            while ((count = input.read(buffer)) > 0) {
                bytes.write(buffer, 0, count);
            }
            input.close();
        }
        connection.disconnect();
        return new String(bytes.toByteArray(), StandardCharsets.UTF_8);
    }
}
