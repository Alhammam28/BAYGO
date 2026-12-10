package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.dashboard.JsonReader;
import com.baymax.baygo.dashboard.MatchLog;
import com.baymax.baygo.dashboard.PathVisualizer;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.mechanisms.StallGuard;
import com.baymax.baygo.paths.Markers;
import com.baymax.baygo.paths.ObstacleRouter;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.paths.PathSketch;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.season.biobuzz.AutoTiming;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoExport;
import com.baymax.baygo.season.biobuzz.BioBuzzFieldRules;
import com.baymax.baygo.shooting.ShotCounter;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.sim.SimulatedMecanum;
import com.baymax.baygo.tuning.DriveCharacterization;
import com.baymax.baygo.tuning.FlywheelFit;
import com.baymax.baygo.tuning.LinearFit;
import com.baymax.baygo.tuning.RelayTuner;
import com.baymax.baygo.util.Checklist;
import com.baymax.baygo.vision.CameraMount;
import com.baymax.baygo.vision.HiveStateDetector;
import com.baymax.baygo.vision.TagLayout;
import com.baymax.baygo.vision.TagObservation;
import com.baymax.baygo.vision.TagRelocalizer;
import com.baymax.baygo.vision.TagVision;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** The tuning, black box, AprilTag, routing, shooting and protection features. */
public class FeaturesTest {

    // ---------------------------------------------------------------- auto-tune

    @Test
    public void flywheelFitFindsTheFeedforward() {
        double kV = 1.0 / 5600;
        double kS = 0.045;
        FlywheelFit fit = new FlywheelFit(12);
        for (double power = 0.3; power <= 1.0001; power += 0.1) {
            double voltage = 12.9 - power * 0.6;
            double effective = power * voltage / 12;
            fit.add(power, voltage, (effective - kS) / kV + Math.sin(power * 40) * 8);
        }
        assertEquals(kV, fit.kV(), kV * 0.02);
        assertEquals(kS, fit.kS(), 0.01);
        assertTrue(fit.fit().rSquared > 0.999);
        assertEquals(2.0, LinearFit.of(new double[] {0, 1, 2}, new double[] {1, 3, 5}).slope, 1e-12);
        System.out.println("Flywheel fit: " + fit.summary());
    }

    /** Turret plant: inertia with friction, power in, angle out. */
    private static double[] turretStep(double angle, double velocity, double power, double dt) {
        double acceleration = 60 * power - 8 * velocity;
        velocity += acceleration * dt;
        return new double[] {angle + velocity * dt, velocity};
    }

    @Test
    public void relayTunerGivesAGoodTurretPid() {
        RelayTuner tuner = new RelayTuner(0, 0.3, 0.01, 4);
        double angle = -0.2;
        double velocity = 0;
        double dt = 0.005;
        double time = 0;
        while (!tuner.isDone() && time < 20) {
            double power = tuner.update(time, angle);
            double[] next = turretStep(angle, velocity, power, dt);
            angle = next[0];
            velocity = next[1];
            time += dt;
        }
        assertTrue("relay test finished", tuner.isDone());
        double[] pid = tuner.pid();
        System.out.println("Relay tune: " + tuner.summary());
        // Step 0.5 rad with that PID: settles without much overshoot.
        angle = 0;
        velocity = 0;
        double integral = 0;
        double lastError = 0.5;
        double peak = 0;
        double settledAt = -1;
        for (time = 0; time < 3; time += dt) {
            double error = 0.5 - angle;
            integral += error * dt;
            double power = Math.max(-1, Math.min(1, pid[0] * error + pid[1] * integral + pid[2] * (error - lastError) / dt));
            lastError = error;
            double[] next = turretStep(angle, velocity, power, dt);
            angle = next[0];
            velocity = next[1];
            peak = Math.max(peak, angle);
            if (settledAt < 0 && Math.abs(0.5 - angle) < 0.02) {
                settledAt = time;
            }
        }
        assertEquals(0.5, angle, 0.02);
        assertTrue("overshoot " + (peak - 0.5), peak < 0.5 * 1.08);
        assertTrue("settles within 1.5 s, took " + settledAt, settledAt > 0 && settledAt < 1.5);
    }

    @Test
    public void driveCharacterizationMeasuresTheRobot() {
        SimulatedMecanum robot = new SimulatedMecanum();
        robot.topSpeed = 55;
        robot.responseTime = 0.3;
        DriveCharacterization drive = new DriveCharacterization();
        double dt = 0.01;
        for (double t = 0; t < 1.6; t += dt) {
            robot.runTeleOp(new Vector2d(1, 0), 0, 1);
            robot.step(dt);
            drive.addDriving(t, robot.getPose().x);
        }
        for (double t = 1.6; t < 3.0; t += dt) {
            robot.stop();
            robot.step(dt);
            drive.addBraking(t, robot.getPose().x);
        }
        System.out.println("Drive: " + drive.summary());
        assertEquals(55, drive.topSpeed(), 5);
        assertTrue(drive.timeConstant() > 0.1 && drive.timeConstant() < 0.8);
        assertTrue(drive.brakingDeceleration() > 10);
    }

    // ---------------------------------------------------------------- black box

    @Test
    public void matchLogRoundTrip() throws Exception {
        MatchLog.Writer writer = new MatchLog.Writer();
        Map<String, String> meta = new LinkedHashMap<>();
        meta.put("opMode", "BIOBUZZ Auto");
        StringBuilder log = new StringBuilder(writer.header(meta));
        for (int i = 0; i < 10; i++) {
            Map<String, Object> values = new LinkedHashMap<>();
            values.put("robot/x", 10.0 + i);
            values.put("robot/y", 20.0);
            values.put("ready", i > 5);
            values.put("aim/advice", i < 3 ? "move closer" : "READY");
            log.append(writer.frame(i * 0.04, values));
        }
        log.append(writer.path(0.2, new double[] {10, 9, 20, 30}));
        log.append(writer.path(0.24, new double[] {10, 9, 20, 30}));
        log.append(writer.logLine(0.3, "volley done"));
        MatchLog.Recording recording = MatchLog.read(log.toString());
        assertEquals("BIOBUZZ Auto", recording.meta.get("opMode"));
        assertEquals(10, recording.series.get("robot/x").size());
        assertEquals(1, recording.series.get("robot/y").size());
        assertEquals(14.0, recording.valueAt("robot/x", 0.17), 1e-9);
        assertEquals(1.0, recording.valueAt("ready", 0.3), 1e-9);
        assertEquals(2, recording.texts.get("aim/advice").size());
        assertEquals(1, recording.paths.size());
        assertEquals("volley done", recording.lines.get(0)[1]);
        assertTrue(Double.isNaN(recording.valueAt("robot/x", -1)));
    }

    // ---------------------------------------------------------------- AprilTags

    @Test
    public void robotSideHelpersResetAndVisionCanSkipCorrections() {
        ShotReadiness readiness = new ShotReadiness();
        readiness.stableSeconds = 0;
        assertTrue(readiness.update(0, 0, 0, 0, true, true).becameReady);
        ShotReadiness.Status idle = readiness.idle("flywheel off");
        assertFalse(idle.ready);
        assertEquals("flywheel off", idle.reason);
        assertTrue("ready again is a new rumble", readiness.update(1, 0, 0, 0, true, true).becameReady);

        ShotCounter counter = new ShotCounter();
        counter.setLoaded(3);
        assertTrue(counter.update(3000, 2600, true));
        assertEquals(2, counter.getLoaded());
        counter.reset();
        assertEquals(0, counter.getShots());
        assertEquals(0, counter.getLoaded());

        StallGuard guard = new StallGuard();
        for (double time = 0; time < 0.5; time += 0.02) {
            guard.filter(time, 1, 9);
        }
        assertEquals(1, guard.getJams());
        guard.reset();
        assertEquals(0, guard.getJams());
        assertEquals(1, guard.filter(1, 1, 0), 1e-9);

        // While the robot drives fast only the HIVE state is read; the pose is corrected when steady.
        TagLayout layout = new TagLayout();
        CameraMount camera = new CameraMount();
        final List<TagObservation> seen = see(layout, camera, Pose.degrees(50, 30, 90), true);
        TagVision vision = new TagVision(() -> seen, layout, camera, null);
        Pose drifted = Pose.degrees(55, 26, 90);
        assertNull(vision.update(drifted, 0, false));
        assertNull(vision.update(drifted, 0.5, false));
        assertEquals(Boolean.TRUE, vision.hive.isUp(TagLayout.Cell.RED_NEAR));
        assertEquals(0, vision.relocalizer.getCorrections());
        Pose corrected = vision.update(drifted, 1.0, true);
        assertNotNull(corrected);
        assertTrue(Math.hypot(corrected.x - 50, corrected.y - 30) < Math.hypot(drifted.x - 50, drifted.y - 30));

        // The exported auto gets a readable Driver Station name.
        PathSketch named = PathSketch.fromMap(JsonReader.parseObject("{\"name\":\"Red \\\"fast\\\" cycle!\","
                + "\"start\":{\"x\":50,\"y\":9,\"h\":90},\"segments\":[{\"end\":[50,20],\"actions\":[{\"kind\":\"SHOOT\"}]}]}"));
        String java = BioBuzzAutoExport.toJava(named, "RED", 5);
        assertTrue(java, java.contains("@Autonomous(name = \"Drawn: Red fast cycle\", group = \"BAYGO Drawn\")"));
        assertTrue(java, java.contains("steps.add(Step.shoot(\"SHOOT\"));"));
    }

    private static List<TagObservation> see(TagLayout layout, CameraMount camera, Pose robot, boolean redNearUp) {
        List<TagObservation> seen = new ArrayList<>();
        for (TagLayout.Cell cell : TagLayout.Cell.values()) {
            boolean up = cell.isNear() == redNearUp;
            if (!cell.isRed()) {
                up = cell.isNear() != redNearUp;
            }
            for (int id : cell.ids) {
                TagLayout.TagPlace place = layout.place(id, up);
                double[] c = camera.toCamera(robot, place.x, place.y, place.z);
                if (c[1] > 5) {
                    seen.add(new TagObservation(id, c[0], c[1], c[2], 60));
                }
            }
        }
        return seen;
    }

    @Test
    public void cameraMathRoundTrips() {
        CameraMount camera = new CameraMount();
        camera.forward = 6;
        camera.left = -2;
        camera.height = 11;
        camera.yaw = Math.toRadians(10);
        camera.pitch = Math.toRadians(35);
        Pose robot = Pose.degrees(40, 30, 70);
        double[] c = camera.toCamera(robot, 59, 66, 46);
        double[] r = camera.toRobot(c[0], c[1], c[2]);
        double cos = Math.cos(robot.heading);
        double sin = Math.sin(robot.heading);
        assertEquals(59, robot.x + r[0] * cos - r[1] * sin, 1e-9);
        assertEquals(66, robot.y + r[0] * sin + r[1] * cos, 1e-9);
        assertEquals(46, r[2], 1e-9);
    }

    @Test
    public void tagsFixTheOdometryAndReadTheHive() {
        TagLayout layout = new TagLayout();
        CameraMount camera = new CameraMount();
        HiveStateDetector hive = new HiveStateDetector(layout, camera);
        TagRelocalizer relocalizer = new TagRelocalizer(layout, camera, hive);
        Pose truth = Pose.degrees(50, 30, 90);
        List<TagObservation> seen = see(layout, camera, truth, true);
        assertFalse("the camera sees tags from the shooting spot", seen.isEmpty());

        // HIVE state: red NEAR is up, confirmed after the hold time.
        hive.update(truth, seen, 0);
        assertNull(hive.isUp(TagLayout.Cell.RED_NEAR));
        hive.update(truth, seen, 0.5);
        assertEquals(Boolean.TRUE, hive.isUp(TagLayout.Cell.RED_NEAR));
        assertEquals(Boolean.FALSE, hive.isUp(TagLayout.Cell.RED_FAR));

        // Odometry 5 in off: the fix finds the truth, the correction moves part of the way.
        Pose drifted = Pose.degrees(55, 26, 90);
        double[] fix = relocalizer.fix(drifted, seen);
        assertNotNull(fix);
        assertEquals(50, fix[0], 0.05);
        assertEquals(30, fix[1], 0.05);
        Pose corrected = relocalizer.correct(drifted, seen, 1.0);
        assertNotNull(corrected);
        assertTrue(Math.hypot(corrected.x - 50, corrected.y - 30) < Math.hypot(drifted.x - 50, drifted.y - 30));

        // A huge jump is ignored once, then trusted when it repeats.
        TagRelocalizer fresh = new TagRelocalizer(layout, camera, hive);
        Pose lost = Pose.degrees(100, 100, 90);
        assertNull(fresh.correct(lost, seen, 2.0));
        Pose reset = fresh.correct(lost, seen, 2.2);
        assertNotNull(reset);
        assertEquals(50, reset.x, 0.05);

        // The HIVE tips: the detector follows.
        List<TagObservation> tipped = see(layout, camera, truth, false);
        hive.update(truth, tipped, 3.0);
        hive.update(truth, tipped, 3.5);
        assertEquals(Boolean.FALSE, hive.isUp(TagLayout.Cell.RED_NEAR));
    }

    @Test
    public void tagCalibrationMeasuresTheCells() {
        TagLayout truth = new TagLayout();
        truth.clusterArm = 17.2;
        truth.clusterDrop = 7.5;
        List<double[]> seen = new ArrayList<>();
        for (boolean up : new boolean[] {true, false}) {
            TagLayout.TagPlace place = truth.place(34, up);
            seen.add(new double[] {Math.abs(place.y - truth.pivotY), place.z, up ? 1 : 0});
        }
        double[] fitted = new TagLayout().fitArmAndDrop(seen);
        assertEquals(17.2, fitted[0], 1e-6);
        assertEquals(7.5, fitted[1], 1e-6);
    }

    // ---------------------------------------------------------------- smart routing

    @Test
    public void routerGoesAroundTheHive() {
        ObstacleRouter router = BioBuzz.router();
        List<Vector2d> straight = router.route(new Vector2d(20, 20), new Vector2d(20, 120));
        assertEquals(2, straight.size());
        List<Vector2d> around = router.route(new Vector2d(20, 72), new Vector2d(124, 72));
        assertTrue("goes around: " + around, around.size() > 2);
        PathChain path = BioBuzz.routedPath(Pose.degrees(20, 72, 0), Pose.degrees(124, 72, 180));
        double closest = Double.POSITIVE_INFINITY;
        for (int i = 0; i < path.size(); i++) {
            for (int step = 0; step <= 50; step++) {
                closest = Math.min(closest, BioBuzz.distanceToFrame(path.getPath(i).getCurve().point(step / 50.0)));
            }
        }
        System.out.println("Routed around the HIVE: " + around.size() + " waypoints, closest " + closest + " in");
        assertTrue("keeps the robot corner off the frame: " + closest, closest >= BioBuzz.ROBOT_RADIUS);
        assertEquals(124, path.getEndPose().x, 1e-6);
        assertEquals(180, Math.abs(Math.toDegrees(path.getEndPose().heading)), 1e-6);
    }

    // ---------------------------------------------------------------- shooting and protection

    @Test
    public void readinessExplainsAndWaits() {
        ShotReadiness readiness = new ShotReadiness();
        assertEquals("CELL is down", readiness.update(0, 0, 0, 0, true, false).reason);
        assertEquals("out of range", readiness.update(0.1, 0, 0, 0, false, true).reason);
        assertTrue(readiness.update(0.2, 400, 0, 0, true, true).reason.startsWith("flywheel"));
        assertEquals("turret aiming", readiness.update(0.3, 0, 0.2, 0, true, true).reason);
        assertEquals("moving too fast", readiness.update(0.4, 0, 0, 30, true, true).reason);
        assertFalse(readiness.update(0.5, 0, 0, 0, true, true).ready);
        ShotReadiness.Status status = readiness.update(0.7, 0, 0, 0, true, true);
        assertTrue(status.ready);
        assertTrue(status.becameReady);
        assertFalse(readiness.update(0.72, 0, 0, 0, true, true).becameReady);
    }

    @Test
    public void shotCounterCountsDips() {
        ShotCounter counter = new ShotCounter();
        counter.setLoaded(3);
        int counted = 0;
        double[] rpms = {3000, 2990, 2600, 2500, 2700, 2950, 2980, 2550, 2600, 2950, 3000};
        for (double rpm : rpms) {
            if (counter.update(3000, rpm, true)) {
                counted++;
            }
        }
        assertEquals(2, counted);
        assertEquals(1, counter.getLoaded());
        assertFalse(counter.update(3000, 2000, false));
    }

    @Test
    public void stallGuardUnjams() {
        StallGuard guard = new StallGuard();
        double time = 0;
        assertEquals(1, guard.filter(time, 1, 2), 1e-9);
        double power = 1;
        for (; time < 0.5 && power > 0; time += 0.02) {
            power = guard.filter(time, 1, 9);
        }
        assertTrue("reverses when stuck", power < 0);
        assertEquals(1, guard.getJams());
        assertTrue(guard.isUnjamming(time));
        for (; time < 1.0; time += 0.02) {
            power = guard.filter(time, 1, 9);
        }
        assertEquals("cooldown: no second unjam right away", 1, guard.getJams());
    }

    @Test
    public void checklistSummary() {
        Checklist checks = new Checklist("Self Test");
        checks.add("battery");
        checks.pass("battery", "13.1 V");
        checks.warn("pinpoint", "drift 0.3 in");
        assertTrue(checks.allPassed());
        checks.fail("flywheel", "no speed");
        assertFalse(checks.allPassed());
        assertEquals("1 pass, 1 warn, 1 fail", checks.summary());
        assertEquals(3, checks.lines().size());
    }

    // ---------------------------------------------------------------- markers, actions and autos

    private static final String AUTO_SKETCH = "{\"name\":\"cycle run\",\"start\":{\"x\":50,\"y\":9,\"h\":90},\"segments\":["
            + "{\"end\":[50,19.5],\"heading\":\"LINEAR\",\"deg\":76,\"markers\":[{\"t\":0.2,\"name\":\"SPIN_UP\"}],"
            + "\"actions\":[{\"kind\":\"SHOOT\"}]},"
            + "{\"controls\":[[36,30]],\"end\":[20,48],\"heading\":\"LINEAR\",\"deg\":180,"
            + "\"markers\":[{\"t\":0.5,\"name\":\"INTAKE_ON\"}],\"actions\":[{\"kind\":\"PICKUP\",\"seconds\":0.8}]},"
            + "{\"controls\":[[36,34]],\"end\":[50,19.5],\"heading\":\"LINEAR\",\"deg\":76},"
            + "{\"end\":[52,22],\"heading\":\"TANGENT\",\"actions\":[{\"kind\":\"WAIT\",\"seconds\":1},{\"kind\":\"SHOOT\"}]}]}";

    @Test
    public void markersAndActionsBecomeAnAuto() {
        PathSketch sketch = PathSketch.fromMap(JsonReader.parseObject(AUTO_SKETCH));
        List<int[]> groups = sketch.driveGroups();
        assertEquals(3, groups.size());
        assertEquals(Arrays.toString(new int[] {2, 4}), Arrays.toString(groups.get(2)));
        final List<String> fired = new ArrayList<>();
        Markers markers = new Markers().on("INTAKE_ON", () -> fired.add("intake"));
        PathChain withCallbacks = sketch.build(markers, 1, 2);
        assertEquals(1, withCallbacks.getCallbacks().size());
        String java = sketch.toJava();
        assertTrue(java, java.contains("cycleRun(Markers markers)"));
        assertTrue(java, java.contains(".atT(0.5, markers.get(\"INTAKE_ON\"))"));

        PathVisualizer visualizer = new PathVisualizer(new FollowerConstants(), 1.25,
                new BioBuzzFieldRules(new DriverControls(), new AutoTiming()));
        Map<String, Object> result = JsonReader.parseObject(visualizer.simulate(AUTO_SKETCH));
        List<?> actions = (List<?>) result.get("actions");
        assertEquals(4, actions.size());
        List<?> markerTimes = (List<?>) result.get("markers");
        assertEquals(2, markerTimes.size());
        String auto = (String) result.get("autoJava");
        assertTrue(auto, auto.contains("public class CycleRun extends LinearOpMode"));
        assertTrue(auto, auto.contains("Step.shoot(\"SHOOT\")"));
        assertTrue(auto, auto.contains("Step.pickup(\"PICKUP\", 0.8)"));
        assertTrue(auto, auto.contains("side.pose(50, 9, 90)"));
        System.out.println("Drawn auto: " + result.get("duration") + " s, " + actions.size() + " actions");
        double duration = (Double) result.get("duration");
        assertTrue("actions add time: " + duration, duration > 6);

        Map<String, Object> route = JsonReader.parseObject(visualizer.route(20, 72, 124, 72, 180));
        assertTrue(((List<?>) route.get("segments")).size() >= 2);
    }
}
