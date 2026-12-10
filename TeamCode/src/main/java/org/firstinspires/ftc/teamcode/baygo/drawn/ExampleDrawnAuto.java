package org.firstinspires.ftc.teamcode.baygo.drawn;

import com.baymax.baygo.paths.BezierCurve;
import com.baymax.baygo.paths.HeadingInterpolator;
import com.baymax.baygo.paths.Markers;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Step;
import com.baymax.baygo.util.Alliance;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.baygo.biobuzz.DrawnAutoRunner;
import org.firstinspires.ftc.teamcode.baygo.biobuzz.DrawnAutoRunner.Side;

import java.util.ArrayList;
import java.util.List;

/**
 * Drawn in the BAYGO Visualizer for RED (simulated: 16.6 s). X during INIT switches
 * alliance: the path turns around the field centre. Save as
 * TeamCode/src/main/java/org/firstinspires/ftc/teamcode/baygo/drawn/ExampleDrawnAuto.java
 */
@Autonomous(name = "Drawn: Example Drawn Auto", group = "BAYGO Drawn")
public class ExampleDrawnAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        DrawnAutoRunner.run(this, Alliance.RED, 50, 9, 90, ExampleDrawnAuto::steps);
    }

    static List<Step> steps(Side side, Markers markers) {
        List<Step> steps = new ArrayList<>();
        steps.add(Step.drive("segment 1", new PathBuilder(side.pose(50, 9, 90))
                .lineTo(side.pose(50, 19.5, 76))
                .atT(0.1, markers.get("SPIN_UP"))
                .build()));
        steps.add(Step.shoot("SHOOT"));
        steps.add(Step.drive("segment 2", new PathBuilder(side.pose(50, 19.5, 76))
                .curveTo(side.pose(36, 30, 0), side.pose(20, 48, 180))
                .atT(0.5, markers.get("INTAKE_ON"))
                .build()));
        steps.add(Step.pickup("PICKUP", 0.8));
        steps.add(Step.drive("segment 3", new PathBuilder(side.pose(20, 48, 180))
                .curveTo(side.pose(36, 34, 0), side.pose(50, 19.5, 76))
                .atT(0.3, markers.get("INTAKE_OFF"))
                .build()));
        steps.add(Step.shoot("SHOOT"));
        steps.add(Step.drive("segment 4", new PathBuilder(side.pose(50, 19.5, 76))
                .lineTo(side.pose(14, 30, 163.74)).tangentHeading()
                .build()));
        steps.add(Step.instant(Step.Kind.SPIN_DOWN, "SPIN_DOWN"));
        return steps;
    }
}
