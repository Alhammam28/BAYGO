package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.paths.PathSketch;

import java.util.List;
import java.util.Locale;

/**
 * Writes a drawn BIOBUZZ auto as a complete OpMode for TeamCode: drives, actions (SHOOT, PICKUP,
 * WAIT...) and markers, run by DrawnAutoRunner with the same steps as BIOBUZZ Auto. The path is
 * written for the alliance it was drawn for; X during INIT turns it around for the other alliance.
 */
public final class BioBuzzAutoExport {
    private BioBuzzAutoExport() {
    }

    public static String toJava(PathSketch sketch, String alliance, double simulatedSeconds) {
        String className = PathSketch.className(sketch.name);
        String drawnFor = "BLUE".equalsIgnoreCase(alliance) ? "BLUE" : "RED";
        StringBuilder code = new StringBuilder();
        code.append("package org.firstinspires.ftc.teamcode.baygo.drawn;\n\n");
        code.append("import com.baymax.baygo.paths.BezierCurve;\n");
        code.append("import com.baymax.baygo.paths.HeadingInterpolator;\n");
        code.append("import com.baymax.baygo.paths.Markers;\n");
        code.append("import com.baymax.baygo.paths.Path;\n");
        code.append("import com.baymax.baygo.paths.PathBuilder;\n");
        code.append("import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Step;\n");
        code.append("import com.baymax.baygo.util.Alliance;\n");
        code.append("import com.qualcomm.robotcore.eventloop.opmode.Autonomous;\n");
        code.append("import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;\n\n");
        code.append("import org.firstinspires.ftc.teamcode.baygo.biobuzz.DrawnAutoRunner;\n");
        code.append("import org.firstinspires.ftc.teamcode.baygo.biobuzz.DrawnAutoRunner.Side;\n\n");
        code.append("import java.util.ArrayList;\n");
        code.append("import java.util.List;\n\n");
        code.append("/**\n");
        code.append(" * Drawn in the BAYGO Visualizer for ").append(drawnFor).append(String.format(Locale.US,
                " (simulated: %.1f s). X during INIT switches\n", simulatedSeconds));
        code.append(" * alliance: the path turns around the field centre. Save as\n");
        code.append(" * TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/drawn/").append(className).append(".java\n");
        code.append(" */\n");
        code.append("@Autonomous(name = \"Drawn: ").append(displayName(sketch.name, className)).append("\", group = \"BAYGO Drawn\")\n");
        code.append("public class ").append(className).append(" extends LinearOpMode {\n");
        code.append("    @Override\n");
        code.append("    public void runOpMode() {\n");
        code.append("        DrawnAutoRunner.run(this, Alliance.").append(drawnFor).append(", ")
                .append(PathSketch.number(sketch.start.x)).append(", ")
                .append(PathSketch.number(sketch.start.y)).append(", ")
                .append(PathSketch.number(Math.toDegrees(sketch.start.heading))).append(", ")
                .append(className).append("::steps);\n");
        code.append("    }\n\n");
        code.append("    static List<Step> steps(Side side, Markers markers) {\n");
        code.append("        List<Step> steps = new ArrayList<>();\n");
        PathSketch.Sided writer = new PathSketch.Sided();
        List<int[]> groups = sketch.driveGroups();
        for (int[] group : groups) {
            String label = group[1] - group[0] == 1
                    ? "segment " + (group[0] + 1)
                    : "segments " + (group[0] + 1) + "-" + group[1];
            code.append("        steps.add(Step.drive(\"").append(label).append("\", new PathBuilder(")
                    .append(writer.pose(sketch.poseBefore(group[0]))).append(")\n");
            sketch.appendSegments(code, writer, group[0], group[1], "                ");
            code.append("                .build()));\n");
            for (PathSketch.Action action : sketch.segments.get(group[1] - 1).actions) {
                code.append("        steps.add(").append(step(action)).append(");\n");
            }
        }
        code.append("        return steps;\n");
        code.append("    }\n");
        code.append("}\n");
        return code.toString();
    }

    private static String step(PathSketch.Action action) {
        String seconds = PathSketch.number(action.seconds);
        switch (action.kind) {
            case "SHOOT":
                return "Step.shoot(\"SHOOT\")";
            case "PICKUP":
                return "Step.pickup(\"PICKUP\", " + seconds + ")";
            case "WAIT":
                return "Step.waitSeconds(\"WAIT\", " + seconds + ")";
            case "WAIT_UNTIL":
                return "Step.waitUntil(\"WAIT_UNTIL\", " + seconds + ")";
            default:
                return "Step.instant(Step.Kind." + action.kind + ", \"" + action.kind + "\")";
        }
    }

    /** The name on the Driver Station: the drawn name with plain characters only. */
    static String displayName(String name, String fallback) {
        String clean = (name == null ? "" : name).replaceAll("[^A-Za-z0-9 _-]+", " ").replaceAll("\\s+", " ").trim();
        if (clean.length() > 40) {
            clean = clean.substring(0, 40).trim();
        }
        return clean.isEmpty() ? fallback : clean;
    }
}
