package com.baymax.baygo.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.baymax.baygo.SimulatedRobot;
import com.baymax.baygo.control.PIDFCoefficients;
import com.baymax.baygo.control.VelocityController;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.season.biobuzz.BioBuzzFieldDrawing;

import org.junit.AfterClass;
import org.junit.Test;

import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

/** BAYGO Dashboard: tuning registry, saving, export, the web server and the live stream. */
public class DashboardTest {
    public static double staticValue = 4;

    public static class SampleConfig {
        public enum Mode {
            SLOW, FAST
        }

        public double gain = 0.5;
        public int count = 3;
        public boolean enabled = true;
        public Mode mode = Mode.SLOW;
        public String name = "bee";
        @Tune(degrees = true)
        public double angle = Math.toRadians(30);
        @Tune(min = 0, max = 1)
        public double limited = 0.5;
        @Tune(hidden = true)
        public double secret = 1;
        public final double constant = 2;
        public final PIDFCoefficients pid = new PIDFCoefficients(0.1, 0, 0.01, 0.02);
    }

    @AfterClass
    public static void stopServer() {
        BaygoDashboard.stop();
    }

    @Test
    public void registryFindsFieldsAndNestedGains() {
        TuningRegistry registry = new TuningRegistry();
        int added = registry.addObject("Sample", "Config.SAMPLE", new SampleConfig());
        assertEquals(11, added);
        assertNotNull(registry.get("Sample/gain"));
        assertNotNull(registry.get("Sample/pid/p"));
        assertNotNull(registry.get("Sample/pid/f"));
        assertNull("hidden field", registry.get("Sample/secret"));
        assertNull("final field", registry.get("Sample/constant"));
        assertEquals(Tunable.Type.CHOICE, registry.get("Sample/mode").getType());
        assertEquals("30", registry.get("Sample/angle").getText());
    }

    @Test
    public void settingValuesChangesTheObject() {
        TuningRegistry registry = new TuningRegistry();
        SampleConfig config = new SampleConfig();
        registry.addObject("Sample", "Config.SAMPLE", config);
        registry.set("Sample/gain", "0.75");
        registry.set("Sample/count", "7");
        registry.set("Sample/enabled", "false");
        registry.set("Sample/mode", "fast");
        registry.set("Sample/angle", "45");
        registry.set("Sample/pid/p", "0.2");
        registry.set("Sample/name", "honey");
        assertEquals(0.75, config.gain, 1e-12);
        assertEquals(7, config.count);
        assertFalse(config.enabled);
        assertEquals(SampleConfig.Mode.FAST, config.mode);
        assertEquals(Math.toRadians(45), config.angle, 1e-12);
        assertEquals(0.2, config.pid.p, 1e-12);
        assertEquals("honey", config.name);
        assertTrue(registry.get("Sample/gain").isChanged());

        expectRejected(registry, "Sample/limited", "2");
        expectRejected(registry, "Sample/gain", "abc");
        expectRejected(registry, "Sample/enabled", "maybe");
        expectRejected(registry, "Sample/nothing", "1");
        assertEquals(0.5, config.limited, 1e-12);

        registry.reset("Sample/gain");
        assertEquals(0.5, config.gain, 1e-12);
        registry.resetAll();
        assertEquals(Math.toRadians(30), config.angle, 1e-12);
        assertEquals(0.1, config.pid.p, 1e-12);
    }

    @Test
    public void savedValuesComeBackAfterARestart() throws IOException {
        File storage = new File(Files.createTempDirectory("baygo").toFile(), "baygo/tuning.properties");
        TuningRegistry before = new TuningRegistry();
        before.setStorage(storage);
        before.addObject("Sample", "Config.SAMPLE", new SampleConfig());
        before.set("Sample/gain", "0.9");
        before.set("Sample/angle", "60");
        assertEquals(2, before.save());
        assertTrue(storage.isFile());

        TuningRegistry after = new TuningRegistry();
        after.setStorage(storage);
        SampleConfig fresh = new SampleConfig();
        after.addObject("Sample", "Config.SAMPLE", fresh);
        assertEquals(0.9, fresh.gain, 1e-12);
        assertEquals(Math.toRadians(60), fresh.angle, 1e-9);
        assertEquals("0.5", after.get("Sample/gain").getDefaultText());
        assertTrue(after.savedIds().contains("Sample/gain"));

        after.forgetSaved();
        assertEquals(0.5, fresh.gain, 1e-12);
        assertFalse(storage.exists());
    }

    @Test
    public void exportWritesJavaForChangedValues() {
        TuningRegistry registry = new TuningRegistry();
        registry.addObject("Sample", "Config.SAMPLE", new SampleConfig());
        assertTrue(registry.toJava().contains("Nothing changed"));
        registry.set("Sample/gain", "0.8");
        registry.set("Sample/mode", "FAST");
        registry.set("Sample/angle", "90");
        String java = registry.toJava();
        assertTrue(java, java.contains("Config.SAMPLE.gain = 0.8;"));
        assertTrue(java, java.contains("code: 0.5"));
        assertTrue(java, java.contains("Config.SAMPLE.mode = com.baymax.baygo.dashboard.DashboardTest.SampleConfig.Mode.FAST;"));
        assertTrue(java, java.contains("Config.SAMPLE.angle = Math.toRadians(90);"));
        assertFalse(java, java.contains("count"));
    }

    @Test
    public void staticsAndReRegisteringKeepEdits() {
        TuningRegistry registry = new TuningRegistry();
        registry.addStatics("Statics", "DashboardTest", DashboardTest.class);
        registry.set("Statics/staticValue", "9");
        assertEquals(9, staticValue, 1e-12);
        registry.reset("Statics/staticValue");
        assertEquals(4, staticValue, 1e-12);

        SampleConfig first = new SampleConfig();
        registry.addObject("Sample", "Config.SAMPLE", first);
        registry.set("Sample/gain", "0.7");
        SampleConfig second = new SampleConfig();
        registry.addObject("Sample", "Config.SAMPLE", second);
        assertEquals("a new OpMode keeps the dashboard value", 0.7, second.gain, 1e-12);
        assertEquals("0.5", registry.get("Sample/gain").getDefaultText());
        registry.set("Sample/gain", "0.6");
        assertEquals(0.6, second.gain, 1e-12);
    }

    @Test
    public void jsonAndNumbersAreClean() {
        assertEquals("\"a\\\"b\\\\c\\n\"", Json.quote("a\"b\\c\n"));
        assertEquals("[1,0.25,null]", Json.toJson(new double[] {1, 0.25, Double.NaN}));
        assertEquals("0.3", Tunable.plain(0.1 + 0.2));
        assertEquals("0.0001724137931", Tunable.plain(1.0 / 5800));
        assertEquals("60", Tunable.plain(60));
        StringBuilder builder = new StringBuilder();
        Json.appendNumber(builder, 1.0 / 3);
        assertEquals("0.333333", builder.toString());
    }

    @Test
    public void velocityControllerUsesFeedforwardPidAndVoltage() {
        VelocityController controller = new VelocityController();
        double kV = 1.0 / 6000;
        assertEquals(0.55, controller.calculate(3000, 3000, 0.02, kV, 0.05, 0.001, 0, 0, 1, 1), 1e-9);
        assertEquals(0.65, controller.calculate(3000, 2900, 0.02, kV, 0.05, 0.001, 0, 0, 1, 1), 1e-9);
        assertEquals(0.55 * 12 / 11, controller.calculate(3000, 3000, 0.02, kV, 0.05, 0.001, 0, 0, 12.0 / 11, 1), 1e-9);
        assertEquals("never reverses", 0, controller.calculate(3000, 9000, 0.02, kV, 0.05, 0.001, 0, 0, 1, 1), 1e-12);
        assertEquals("limited", 0.8, controller.calculate(6000, 0, 0.02, kV, 0.05, 0.001, 0, 0, 1, 0.8), 1e-12);
        assertEquals("target 0 stops", 0, controller.calculate(0, 3000, 0.02, kV, 0.05, 0.001, 0, 0, 1, 1), 1e-12);
    }

    @Test
    public void serverServesThePageTheApiAndTheLiveStream() throws Exception {
        assertTrue(BaygoDashboard.start(0, true));
        int port = BaygoDashboard.getPort();
        assertTrue(port > 0);
        String base = "http://127.0.0.1:" + port;
        SampleConfig config = new SampleConfig();
        BaygoDashboard.tune("ServerTest", "Config.SERVER", config);
        BaygoDashboard.setField("BIOBUZZ", BioBuzzFieldDrawing.create());

        Response page = request("GET", base + "/", null);
        assertEquals(200, page.status);
        assertTrue(page.body.contains("BAYGO"));
        assertEquals(200, request("GET", base + "/app.js", null).status);
        assertEquals(200, request("GET", base + "/style.css", null).status);
        assertEquals(404, request("GET", base + "/nothing", null).status);

        Response state = request("GET", base + "/api/state", null);
        assertTrue(state.body.contains("\"id\":\"ServerTest/gain\""));

        Response set = request("POST", base + "/api/set", "id=ServerTest%2Fgain&value=0.65");
        assertEquals(set.body, 200, set.status);
        assertTrue(set.body.contains("\"ok\":true"));
        assertEquals(0.65, config.gain, 1e-12);
        Response bad = request("POST", base + "/api/set", "id=ServerTest%2Flimited&value=5");
        assertEquals(400, bad.status);
        assertTrue(bad.body.contains("between"));
        assertTrue(request("GET", base + "/api/export", null).body.contains("Config.SERVER.gain = 0.65;"));
        assertEquals(200, request("POST", base + "/api/reset", "id=ServerTest%2Fgain").status);
        assertEquals(0.5, config.gain, 1e-12);

        BaygoDashboard.setPlanner(new com.baymax.baygo.season.biobuzz.BioBuzzPlanner(
                new FollowerConstants(), new com.baymax.baygo.robot.DriverControls(),
                new com.baymax.baygo.season.biobuzz.AutoTiming()));
        Response planner = request("GET", base + "/api/planner", null);
        assertTrue(planner.body, planner.body.contains("\"available\":true"));
        assertTrue(planner.body.contains("\"routine\":[\"FULL\",\"CYCLE\""));
        Response plan = request("GET", base + "/api/plan?alliance=RED&routine=FULL&start=CELL_SIDE&partner=NONE", null);
        assertEquals(plan.body, 200, plan.status);
        assertTrue(plan.body.contains("\"routine\":\"FULL\""));
        assertTrue(plan.body.contains("\"tips\":["));
        int before = BaygoDashboard.tuning().getVersion();
        double parkY = com.baymax.baygo.season.biobuzz.BioBuzz.SPOTS.parkY;
        Response moved = request("POST", base + "/api/plan/spot", "spot=park&x=14&y=106&alliance=RED&routine=FULL&start=CELL_SIDE&partner=NONE");
        assertEquals(moved.body, 200, moved.status);
        assertEquals(106, com.baymax.baygo.season.biobuzz.BioBuzz.SPOTS.parkY, 1e-9);
        assertTrue(BaygoDashboard.tuning().getVersion() > before);
        com.baymax.baygo.season.biobuzz.BioBuzz.SPOTS.parkY = parkY;

        // A bare request uses the planner defaults: CYCLE with a SUPPORT partner.
        Response defaults = request("GET", base + "/api/plan", null);
        assertEquals(defaults.body, 200, defaults.status);
        assertTrue(defaults.body, defaults.body.contains("\"routine\":\"CYCLE\""));
        assertTrue(defaults.body, defaults.body.contains("\"routine\":\"SUPPORT\""));

        // While an OpMode runs, the planner waits so it never slows the robot loop.
        BaygoDashboard.opModeChanged("Test", "RUNNING");
        Response busy = request("GET", base + "/api/plan?routine=FULL&partner=NONE", null);
        assertEquals(busy.body, 409, busy.status);
        assertTrue(busy.body, busy.body.contains("OpMode is running"));
        assertEquals(409, request("POST", base + "/api/plan/spot", "spot=park&x=14&y=106").status);
        BaygoDashboard.plannerWhileRunning = true;
        try {
            assertEquals(200, request("GET", base + "/api/plan?routine=PARK_ONLY&partner=NONE", null).status);
        } finally {
            BaygoDashboard.plannerWhileRunning = false;
            BaygoDashboard.opModeChanged("Test", "STOPPED");
        }
        assertEquals(200, request("GET", base + "/api/plan?routine=PARK_ONLY&partner=NONE", null).status);
        BaygoDashboard.setPlanner(null);

        // The path Visualizer: draw, drive, check, export.
        assertTrue(request("GET", base + "/api/visualizer", null).body.contains("\"available\":false"));
        BaygoDashboard.setVisualizer(new PathVisualizer(new FollowerConstants(), 1.25,
                new com.baymax.baygo.season.biobuzz.BioBuzzFieldRules(new com.baymax.baygo.robot.DriverControls())));
        Response visualizerInfo = request("GET", base + "/api/visualizer", null);
        assertTrue(visualizerInfo.body, visualizerInfo.body.contains("\"available\":true"));
        assertTrue(visualizerInfo.body, visualizerInfo.body.contains("\"Shot 1\":["));
        String sketch = "{\"start\":{\"x\":20,\"y\":20,\"h\":0},\"segments\":[{\"end\":[50,30],\"heading\":\"TANGENT\"}]}";
        Response drawn = request("POST", base + "/api/visualizer/simulate",
                "sketch=" + java.net.URLEncoder.encode(sketch, "UTF-8"));
        assertEquals(drawn.body, 200, drawn.status);
        assertTrue(drawn.body, drawn.body.contains("\"finished\":true"));
        assertTrue(drawn.body, drawn.body.contains("new PathBuilder("));
        Response broken = request("POST", base + "/api/visualizer/simulate", "sketch=%7B%22start%22%3A1%7D");
        assertEquals(broken.body, 400, broken.status);
        BaygoDashboard.setVisualizer(null);

        Response field = request("GET", base + "/api/field", null);
        assertTrue(field.body.contains("\"name\":\"BIOBUZZ\""));
        assertTrue(field.body.contains("\"t\":\"rect\""));
        assertTrue(field.body, field.body.contains("\"t\":\"image\",\"src\":\"/fields/biobuzz.webp\""));
        HttpURLConnection map = (HttpURLConnection) new URL(base + "/fields/biobuzz.webp").openConnection();
        assertEquals(200, map.getResponseCode());
        assertEquals("image/webp", map.getContentType());
        assertTrue("the season map is a real picture", map.getContentLength() > 20000);
        map.disconnect();
        assertEquals(404, request("GET", base + "/fields/../app.js", null).status);
        assertEquals(404, request("GET", base + "/fields/missing.webp", null).status);

        SimulatedRobot robot = new SimulatedRobot();
        Follower follower = new Follower(robot, robot, new FollowerConstants(), robot.clock);
        follower.setStartingPose(new Pose(20, 30, 0));
        follower.followPath(follower.pathTo(new Pose(60, 30, 0)));
        for (int i = 0; i < 20; i++) {
            follower.update();
            robot.step(0.01);
        }
        BaygoDashboard.showFollower(follower);
        BaygoDashboard.put("test/value", 42);
        Response telemetry = request("GET", base + "/api/telemetry", null);
        assertTrue(telemetry.body, telemetry.body.contains("\"test/value\":42"));
        assertTrue(telemetry.body.contains("\"robot/x\""));
        assertTrue(telemetry.body.contains("\"robot\":[{\"t\":\"robot\""));
        assertTrue(telemetry.body.contains("\"path\":[{\"t\":\"path\""));

        Response history = request("GET", base + "/api/history?keys=test%2Fvalue,robot%2Fx", null);
        assertTrue(history.body, history.body.contains("\"test/value\":[["));
        assertTrue(history.body, history.body.contains("\"robot/x\":[["));

        HttpURLConnection stream = (HttpURLConnection) new URL(base + "/api/stream").openConnection();
        stream.setReadTimeout(4000);
        BufferedReader reader = new BufferedReader(new InputStreamReader(stream.getInputStream(), StandardCharsets.UTF_8));
        BaygoDashboard.put("test/live", 7);
        boolean received = false;
        long deadline = System.currentTimeMillis() + 4000;
        String line;
        while (!received && System.currentTimeMillis() < deadline && (line = reader.readLine()) != null) {
            received = line.startsWith("data: ") && line.contains("\"test/live\":7");
        }
        stream.disconnect();
        assertTrue("live stream sends the new value", received);
    }

    @Test
    public void blackBoxProfilesSuggestionsAndRobotSync() throws Exception {
        assertTrue(BaygoDashboard.start(0, true));
        String base = "http://127.0.0.1:" + BaygoDashboard.getPort();
        File folder = Files.createTempDirectory("baygo-link").toFile();
        File previousLogs = MatchRecorder.getFolder();
        File previousStorage = BaygoDashboard.tuning().getStorage();
        MatchRecorder.setFolder(new File(folder, "logs"));
        BaygoDashboard.tuning().setStorage(new File(folder, "robot/tuning.properties"));
        try {
            // The black box: a RUNNING OpMode is recorded, then read back and replayed.
            BaygoDashboard.opModeChanged("Black Box", "INIT");
            BaygoDashboard.opModeChanged("Black Box", "RUNNING");
            assertNotNull("recording while running", MatchRecorder.currentFile());
            for (int i = 0; i <= 10; i++) {
                BaygoDashboard.put("box/x", i * 2.0);
                BaygoDashboard.put("box/mode", i < 5 ? "NEAR" : "FAR");
                Thread.sleep(30);
            }
            BaygoDashboard.log("volley done");
            Thread.sleep(200);
            BaygoDashboard.opModeChanged("Black Box", "STOPPED");
            assertNull("stopped recording", MatchRecorder.currentFile());

            Response logs = request("GET", base + "/api/logs", null);
            assertEquals(logs.body, 200, logs.status);
            assertTrue(logs.body, logs.body.contains("_Black-Box.baygolog"));
            String name = MatchRecorder.list().get(0).getName();
            Response file = request("GET", base + "/api/logs/get?name=" + name, null);
            assertEquals(200, file.status);
            MatchLog.Recording recording = MatchLog.read(file.body);
            assertEquals("Black Box", recording.meta.get("opMode"));
            assertTrue("about a third of a second recorded", recording.duration > 0.25);
            assertEquals(20, recording.valueAt("box/x", recording.duration + 1), 1e-9);
            assertTrue(Double.isNaN(recording.valueAt("box/x", -1)));
            assertTrue(recording.texts.containsKey("box/mode"));
            boolean logged = false;
            for (Object[] line : recording.lines) {
                logged |= String.valueOf(line[1]).contains("volley done");
            }
            assertTrue("log lines are recorded", logged);
            assertEquals(404, request("GET", base + "/api/logs/get?name=..%2Frobot%2Ftuning.properties", null).status);
            assertEquals(200, request("POST", base + "/api/logs/delete", "name=" + name).status);
            assertTrue(MatchRecorder.list().isEmpty());

            // Auto-tune suggestions and the self-test checklist travel with the telemetry.
            SampleConfig robotConfig = new SampleConfig();
            BaygoDashboard.tune("LinkTest", "Config.LINK", robotConfig);
            BaygoDashboard.clearSuggestions();
            BaygoDashboard.clearChecklist();
            BaygoDashboard.suggest("LinkTest/gain", 0.8, "auto-tune");
            BaygoDashboard.check("Self test", "Battery", "PASS", "12.9 V");
            BaygoDashboard.check("Self test", "Flywheel", "FAIL", "no speed");
            Response telemetry = request("GET", base + "/api/telemetry", null);
            assertTrue(telemetry.body, telemetry.body.contains(
                    "\"suggestions\":[{\"id\":\"LinkTest/gain\",\"value\":0.8,\"reason\":\"auto-tune\"}]"));
            assertTrue(telemetry.body, telemetry.body.contains(
                    "\"checklist\":{\"title\":\"Self test\",\"items\":[{\"name\":\"Battery\",\"status\":\"PASS\",\"detail\":\"12.9 V\"},"));
            assertEquals(200, request("POST", base + "/api/suggestions/clear", "id=LinkTest%2Fgain").status);
            assertTrue(request("GET", base + "/api/telemetry", null).body.contains("\"suggestions\":[]"));
            assertEquals(200, request("POST", base + "/api/checklist/clear", "").status);
            assertTrue(request("GET", base + "/api/telemetry", null).body.contains("\"checklist\":{\"title\":\"\",\"items\":[]}"));

            // Profiles: keep every value under a name and put them back later.
            assertEquals(200, request("POST", base + "/api/set", "id=LinkTest%2Fgain&value=0.7").status);
            Response saved = request("POST", base + "/api/profiles/save", "name=competition");
            assertEquals(saved.body, 200, saved.status);
            assertTrue(saved.body, saved.body.contains("\"profiles\":[\"competition\"]"));
            assertEquals(200, request("POST", base + "/api/set", "id=LinkTest%2Fgain&value=0.2").status);
            assertEquals(0.2, robotConfig.gain, 1e-12);
            Response loaded = request("POST", base + "/api/profiles/load", "name=competition");
            assertEquals(loaded.body, 200, loaded.status);
            assertEquals(0.7, robotConfig.gain, 1e-12);
            assertEquals(400, request("POST", base + "/api/profiles/save", "name=..%2Fevil").status);
            assertEquals(400, request("POST", base + "/api/profiles/load", "name=missing").status);
            assertTrue(request("GET", base + "/api/profiles", null).body.contains("competition"));
            Response deleted = request("POST", base + "/api/profiles/delete", "name=competition");
            assertTrue(deleted.body, deleted.body.contains("\"deleted\":true"));
            assertTrue(deleted.body, deleted.body.contains("\"profiles\":[]"));

            // Robot sync: the laptop compares, sends and fetches values (this server plays the robot).
            TuningRegistry laptop = new TuningRegistry();
            SampleConfig laptopConfig = new SampleConfig();
            laptop.addObject("LinkTest", "Config.LINK", laptopConfig);
            laptop.set("LinkTest/gain", "0.7");
            laptop.set("LinkTest/count", "9");
            RobotLink link = new RobotLink(laptop);
            assertFalse(RobotLink.allowed("http://example.com:8099"));
            assertTrue(RobotLink.allowed("http://192.168.43.1:8099"));
            try {
                link.compare("http://example.com:8099");
                fail("only robot addresses");
            } catch (IOException expected) {
                assertTrue(expected.getMessage().contains("not a robot address"));
            }
            String compared = Json.toJson(link.compare(base));
            assertTrue(compared, compared.contains("{\"id\":\"LinkTest/count\",\"laptop\":\"9\",\"robot\":\"3\"}"));
            assertFalse("equal values are not differences", compared.contains("\"id\":\"LinkTest/gain\""));

            BaygoDashboard.setRobotLink(link);
            Response viaPage = request("GET", base + "/api/robot/compare?robot=" + java.net.URLEncoder.encode(base, "UTF-8"), null);
            assertEquals(viaPage.body, 200, viaPage.status);
            assertTrue(viaPage.body, viaPage.body.contains("\"id\":\"LinkTest/count\""));
            Response pushed = request("POST", base + "/api/robot/push",
                    "robot=" + java.net.URLEncoder.encode(base, "UTF-8") + "&ids=LinkTest%2Fcount&save=true");
            assertEquals(pushed.body, 200, pushed.status);
            assertTrue(pushed.body, pushed.body.contains("\"sent\":[\"LinkTest/count\"]"));
            assertEquals(9, robotConfig.count);
            assertTrue("saved on the robot", BaygoDashboard.tuning().savedIds().contains("LinkTest/count"));

            assertEquals(200, request("POST", base + "/api/set", "id=LinkTest%2Fname&value=wasp").status);
            java.util.Map<String, Object> pulled = link.pull(base, java.util.Arrays.asList("LinkTest/name", "Missing/id"));
            assertEquals("wasp", laptopConfig.name);
            assertEquals(java.util.Arrays.asList("LinkTest/name"), pulled.get("copied"));
            assertTrue(String.valueOf(pulled.get("failed")).contains("Missing/id"));
        } finally {
            BaygoDashboard.setRobotLink(null);
            BaygoDashboard.opModeChanged("Black Box", "STOPPED");
            BaygoDashboard.tuning().reset("LinkTest/gain");
            BaygoDashboard.tuning().reset("LinkTest/count");
            BaygoDashboard.tuning().reset("LinkTest/name");
            BaygoDashboard.tuning().setStorage(previousStorage);
            MatchRecorder.setFolder(previousLogs);
        }
    }

    @Test
    public void hardwareTabSectionsAndOpModeButtons() throws Exception {
        assertTrue(BaygoDashboard.start(0, true));
        String base = "http://127.0.0.1:" + BaygoDashboard.getPort();

        // Hardware tab: each part with what its motor and gearing mean, plus the motor and servo catalog.
        com.baymax.baygo.mechanisms.Turret.Config turret = new com.baymax.baygo.mechanisms.Turret.Config()
                .model(com.baymax.baygo.hardware.MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0);
        BaygoDashboard.part("Test turret", turret);
        Response hardware = request("GET", base + "/api/hardware", null);
        assertEquals(hardware.body, 200, hardware.status);
        assertTrue(hardware.body, hardware.body.contains("{\"name\":\"Test turret\",\"info\":{\"motor\":\"goBILDA Yellow Jacket 3.7:1"));
        assertTrue(hardware.body, hardware.body.contains("\"ticks per turret turn\":\"1030.6\""));
        for (String id : new String[] {"GOBILDA_435_RPM", "GOBILDA_30_RPM", "REV_HD_HEX_20", "REV_HD_HEX_SPUR_40",
                "REV_CORE_HEX", "GOBILDA_TORQUE", "REV_SMART_SERVO", "AXON_MICRO_PLUS", "AXON_MAX_PLUS"}) {
            assertTrue(id, hardware.body.contains("\"id\":\"" + id + "\""));
        }
        assertFalse("CUSTOM is not a catalog entry", hardware.body.contains("\"id\":\"CUSTOM\""));

        // The Tuning tab lists the models by their short names; the value stays the constant's name.
        BaygoDashboard.tune("HardwareTest", "Config.HARDWARE", turret);
        Response tuningState = request("GET", base + "/api/state", null);
        assertTrue(tuningState.body, tuningState.body.contains("\"value\":\"GOBILDA_1620_RPM\""));
        assertTrue(tuningState.body, tuningState.body.contains(
                "\"choiceLabels\":[\"Custom (type the ticks)\",\"goBILDA 6000 rpm (1:1)\",\"goBILDA 1620 rpm (3.7:1)\""));
        assertTrue(tuningState.body, tuningState.body.contains("\"REV HD Hex 20:1 (UltraPlanetary)\""));
        assertTrue(tuningState.body, tuningState.body.contains("\"REV HD Hex 40:1 (spur)\",\"REV Core Hex (125 rpm)\"]"));

        // A model picked on the Tuning tab shows on the Hardware tab at once.
        Response picked = request("POST", base + "/api/set", "id=HardwareTest%2FmotorModel&value=GOBILDA_435_RPM");
        assertEquals(picked.body, 200, picked.status);
        turret.applyModel();
        assertTrue(request("GET", base + "/api/hardware", null).body.contains("13.7:1 (435 rpm)"));
        assertEquals(384.5 * 139.0 / 14.0, turret.ticksPerTurretRevolution, 1e-9);

        // Sections: headings over groups on the Tuning tab, replaced when the title is used again.
        BaygoDashboard.section("Test section", "GroupA", "GroupB");
        BaygoDashboard.section("Test section", "GroupA", "GroupC");
        Response state = request("GET", base + "/api/state", null);
        assertTrue(state.body, state.body.contains("{\"title\":\"Test section\",\"groups\":[\"GroupA\",\"GroupC\"]}"));
        assertFalse(state.body, state.body.contains("\"GroupB\""));

        // OpMode buttons: shown while the OpMode runs, pressed on the page, taken once in the loop.
        BaygoDashboard.opModeChanged("Zero Test", "INIT");
        BaygoDashboard.action("Turret", "Turret: right end here", "This is the right end (saved)");
        BaygoDashboard.action("Turret", "Turret: left end here", "This is the left end (saved)");
        Response telemetry = request("GET", base + "/api/telemetry", null);
        assertTrue(telemetry.body, telemetry.body.contains(
                "{\"group\":\"Turret\",\"name\":\"Turret: right end here\",\"help\":\"This is the right end (saved)\"}"));
        assertNull(BaygoDashboard.takeAction());
        Response pressed = request("POST", base + "/api/action", "name=" + java.net.URLEncoder.encode("Turret: left end here", "UTF-8"));
        assertEquals(pressed.body, 200, pressed.status);
        assertEquals(404, request("POST", base + "/api/action", "name=Unknown").status);
        assertEquals(404, request("POST", base + "/api/action", "").status);
        assertEquals("Turret: left end here", BaygoDashboard.takeAction());
        assertNull("each press is taken once", BaygoDashboard.takeAction());

        // A new OpMode starts without the old buttons.
        BaygoDashboard.opModeChanged("Zero Test", "STOPPED");
        String afterStop = request("GET", base + "/api/telemetry", null).body;
        assertFalse(afterStop, afterStop.contains("\"actions\":"));
        assertEquals(404, request("POST", base + "/api/action", "name=" + java.net.URLEncoder.encode("Turret: left end here", "UTF-8")).status);
    }

    private static void expectRejected(TuningRegistry registry, String id, String text) {
        try {
            registry.set(id, text);
            fail(id + " accepted " + text);
        } catch (IllegalArgumentException expected) {
            assertNotNull(expected.getMessage());
        }
    }

    private static final class Response {
        final int status;
        final String body;

        Response(int status, String body) {
            this.status = status;
            this.body = body;
        }
    }

    private static Response request(String method, String url, String form) throws IOException {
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
        return new Response(status, new String(bytes.toByteArray(), StandardCharsets.UTF_8));
    }
}
