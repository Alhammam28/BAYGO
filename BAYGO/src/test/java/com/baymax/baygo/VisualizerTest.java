package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.baymax.baygo.dashboard.JsonReader;
import com.baymax.baygo.dashboard.PathVisualizer;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.paths.PathSketch;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.season.biobuzz.BioBuzzFieldRules;

import org.junit.Assume;
import org.junit.Test;

import java.io.File;
import java.lang.reflect.Method;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;
import java.util.Map;

/** The path Visualizer: reading the page's JSON, building the chain, driving it and the Java it writes. */
public class VisualizerTest {
    private static final String SKETCH = "{\"name\":\"to the flower\",\"alliance\":\"RED\","
            + "\"start\":{\"x\":50,\"y\":9,\"h\":90},\"segments\":["
            + "{\"end\":[50,20],\"heading\":\"LINEAR\",\"deg\":90},"
            + "{\"controls\":[[40,40]],\"end\":[20,48],\"heading\":\"TANGENT\"},"
            + "{\"controls\":[[30,60],[30,80]],\"end\":[20,96],\"heading\":\"CONSTANT\",\"deg\":180},"
            + "{\"controls\":[[10,100],[12,110],[20,115]],\"end\":[24,120],\"heading\":\"LINEAR\",\"deg\":-90},"
            + "{\"end\":[40,124],\"heading\":\"FACING_POINT\",\"face\":[59.25,88.5]}]}";

    @Test
    public void jsonReaderReadsWhatThePageSends() {
        Map<String, Object> map = JsonReader.parseObject("{\"a\":[1,-2.5e1,{\"b\":true}],\"s\":\"x\\\"y\\u0041\",\"n\":null}");
        List<?> list = (List<?>) map.get("a");
        assertEquals(1.0, (Double) list.get(0), 0);
        assertEquals(-25.0, (Double) list.get(1), 0);
        assertEquals(Boolean.TRUE, ((Map<?, ?>) list.get(2)).get("b"));
        assertEquals("x\"yA", map.get("s"));
        assertTrue(map.containsKey("n"));
        for (String bad : new String[] {"{", "[1,]", "{\"a\" 1}", "tru", "{} x"}) {
            try {
                JsonReader.parse(bad);
                fail("accepted " + bad);
            } catch (IllegalArgumentException expected) {
                // good
            }
        }
    }

    @Test
    public void sketchBuildsEveryHeadingRule() {
        PathSketch sketch = PathSketch.fromMap(JsonReader.parseObject(SKETCH));
        PathChain chain = sketch.build();
        assertEquals(5, chain.size());
        assertEquals(new Vector2d(50, 20).distanceTo(chain.getPath(0).getEndPoint()), 0, 1e-9);
        assertEquals(90, Math.toDegrees(chain.getPath(0).getEndPose().heading), 1e-6);
        // TANGENT ends facing along the curve, CONSTANT holds 180, LINEAR ends at -90.
        Vector2d tangent = chain.getPath(1).getCurve().tangent(1);
        assertEquals(tangent.angle(), chain.getPath(1).getEndPose().heading, 1e-6);
        assertEquals(180, Math.abs(Math.toDegrees(chain.getPath(2).getHeadingGoal(0.3))), 1e-6);
        assertEquals(-90, Math.toDegrees(chain.getPath(3).getEndPose().heading), 1e-6);
        Pose end = chain.getEndPose();
        assertEquals(Math.atan2(88.5 - 124, 59.25 - 40), end.heading, 1e-6);
    }

    @Test
    public void javaCodeBuildsTheSameChain() throws Exception {
        PathSketch sketch = PathSketch.fromMap(JsonReader.parseObject(SKETCH));
        String code = sketch.toJava();
        assertTrue(code, code.contains("public static PathChain toTheFlower()"));
        assertTrue(code, code.contains("TO_THE_FLOWER_START = Pose.degrees(50, 9, 90)"));
        assertTrue(code, code.contains(".lineTo(Pose.degrees(50, 20, 90))"));
        assertTrue(code, code.contains(".curveTo(new Pose(40, 40), Pose.degrees(20, 48, "));
        assertTrue(code, code.contains(".constantHeading(Math.toRadians(180))"));
        assertTrue(code, code.contains(".addPath(new Path(new BezierCurve("));
        assertTrue(code, code.contains(".facingPoint(new Vector2d(59.25, 88.5))"));

        // javax.tools is not on the Android compile classpath, so reach the JDK compiler by reflection.
        Object compiler = Class.forName("javax.tools.ToolProvider").getMethod("getSystemJavaCompiler").invoke(null);
        Assume.assumeNotNull(compiler);
        Method run = Class.forName("javax.tools.Tool").getMethod("run",
                java.io.InputStream.class, java.io.OutputStream.class, java.io.OutputStream.class, String[].class);
        File folder = Files.createTempDirectory("baygo-visualizer").toFile();
        File source = new File(folder, "visualizertest/Generated.java");
        assertTrue(source.getParentFile().mkdirs());
        String unit = "package visualizertest;\n"
                + "import com.baymax.baygo.geometry.Pose;\n"
                + "import com.baymax.baygo.geometry.Vector2d;\n"
                + "import com.baymax.baygo.paths.*;\n"
                + "public class Generated {\n" + code + "}\n";
        Files.write(source.toPath(), unit.getBytes(StandardCharsets.UTF_8));
        int result = (Integer) run.invoke(compiler, null, null, null,
                new String[] {"-cp", System.getProperty("java.class.path"), "-d", folder.getPath(), source.getPath()});
        assertEquals("generated code compiles:\n" + code, 0, result);
        try (URLClassLoader loader = new URLClassLoader(new URL[] {folder.toURI().toURL()}, getClass().getClassLoader())) {
            Method method = loader.loadClass("visualizertest.Generated").getMethod("toTheFlower");
            PathChain exported = (PathChain) method.invoke(null);
            PathChain drawn = sketch.build();
            assertEquals(drawn.size(), exported.size());
            for (int i = 0; i < drawn.size(); i++) {
                for (double t = 0; t <= 1.0001; t += 0.25) {
                    Vector2d a = drawn.getPath(i).getCurve().point(t);
                    Vector2d b = exported.getPath(i).getCurve().point(t);
                    assertEquals("segment " + i + " point at " + t, 0, a.distanceTo(b), 0.02);
                    double headingGap = Math.abs(Math.IEEEremainder(
                            drawn.getPath(i).getHeadingGoal(t) - exported.getPath(i).getHeadingGoal(t), 2 * Math.PI));
                    assertEquals("segment " + i + " heading at " + t, 0, headingGap, 1e-3);
                }
            }
        }
    }

    @Test
    public void visualizerDrivesThePathAndChecksTheField() {
        PathVisualizer visualizer = new PathVisualizer(new FollowerConstants(), 1.25, new BioBuzzFieldRules(new DriverControls()));
        String info = visualizer.info();
        assertTrue(info, info.contains("\"Shot 1\":["));
        assertTrue(info, info.contains("\"Start CELL SIDE\":[50,9,90]"));

        String reply = visualizer.simulate(SKETCH);
        Map<String, Object> result = JsonReader.parseObject(reply);
        assertEquals(Boolean.TRUE, result.get("finished"));
        double duration = (Double) result.get("duration");
        assertTrue("duration " + duration, duration > 2 && duration < 15);
        assertTrue((Double) result.get("endError") < 2);
        assertEquals(5, ((List<?>) result.get("segments")).size());
        assertTrue(((List<?>) result.get("samples")).size() > 20);
        assertTrue(((List<?>) result.get("warnings")).isEmpty());
        assertTrue(((String) result.get("java")).contains("new PathBuilder("));
        System.out.println("Visualizer: " + duration + " s, " + result.get("length") + " in, max error " + result.get("maxError"));

        // Straight through the middle: hits the HIVE frame and crosses to the blue side.
        String through = "{\"start\":{\"x\":30,\"y\":72,\"h\":0},\"segments\":[{\"end\":[114,72],\"heading\":\"TANGENT\"}]}";
        List<?> warnings = (List<?>) JsonReader.parseObject(visualizer.simulate(through)).get("warnings");
        assertTrue(warnings.toString(), warnings.toString().contains("HIVE frame"));
        assertTrue(warnings.toString(), warnings.toString().contains("G402"));
        assertFalse(((List<?>) JsonReader.parseObject(visualizer.simulate(through)).get("marks")).isEmpty());
    }

    @Test
    public void footprintGeometry() {
        // An 18 in robot centred 30 in from the HIVE centre along x is clear; 33.5 in at 45 degrees touches.
        assertFalse(BioBuzzFieldRules.robotHitsBox(72 - 24.73 - 9.5, 72, 0, 9, 72, 72, 24.73, 19.475));
        assertTrue(BioBuzzFieldRules.robotHitsBox(72 - 24.73 - 9.5, 72, Math.PI / 4, 9, 72, 72, 24.73, 19.475));
        assertFalse(BioBuzzFieldRules.outsideWalls(9, 9, 0, 9, 0.5));
        assertTrue(BioBuzzFieldRules.outsideWalls(9, 9, Math.PI / 4, 9, 0.5));
        assertNotNull(new BioBuzzFieldRules(null).landmarks().get("PARK"));
    }
}
