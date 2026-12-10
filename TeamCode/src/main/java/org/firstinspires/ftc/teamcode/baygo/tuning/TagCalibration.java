package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.util.Alliance;
import com.baymax.baygo.vision.CameraMount;
import com.baymax.baygo.vision.TagLayout;
import com.baymax.baygo.vision.TagObservation;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.TagCamera;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Measures where the BIOBUZZ CELL tags really are. Put the robot exactly on a start position with
 * the HIVES as at the start of a match (red NEAR CELL up, blue FAR CELL up) or both tipped (Y),
 * so the camera sees tags. It collects 5 s of sightings, fits the cluster arm and drop of
 * TagLayout and suggests them on the dashboard. Measure the camera mount (BaygoConfig.CAMERA)
 * first: the fit is only as good as the camera position.
 */
@TeleOp(name = "BAYGO 11 - Tag Calibration", group = "BAYGO Tuning")
public class TagCalibration extends LinearOpMode {
    private static final double COLLECT_SECONDS = 5;

    @Override
    public void runOpMode() {
        TagCamera camera = TagCamera.create(hardwareMap, TagCamera.DEFAULT_NAME);
        Alliance alliance = Alliance.RED;
        StartPosition start = StartPosition.CELL_SIDE;
        boolean tipped = false;

        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) {
                alliance = alliance.opposite();
            }
            if (gamepad1.dpadRightWasPressed()) {
                start = start.next();
            }
            if (gamepad1.dpadLeftWasPressed()) {
                start = start.previous();
            }
            if (gamepad1.yWasPressed()) {
                tipped = !tipped;
            }
            telemetry.addLine(camera == null ? "No \"" + TagCamera.DEFAULT_NAME + "\" in the configuration!" : "Tag Calibration");
            telemetry.addData("[X] Alliance", alliance);
            telemetry.addData("[D-pad L/R] Robot exactly at", "%s %s", start, start.pose(alliance));
            telemetry.addData("[Y] HIVES", tipped ? "both TIPPED (red FAR up, blue NEAR up)" : "as at match start (red NEAR up, blue FAR up)");
            telemetry.addLine("Press START: collects 5 s while the robot stays still.");
            telemetry.update();
        }
        if (camera == null || isStopRequested()) {
            if (camera != null) {
                camera.close();
            }
            return;
        }

        TagLayout layout = BaygoConfig.TAGS;
        CameraMount mount = BaygoConfig.CAMERA;
        Pose robot = start.pose(alliance);
        List<double[]> samples = new ArrayList<>();
        double sideError = 0;
        int sideCount = 0;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < COLLECT_SECONDS) {
            for (TagObservation tag : camera.latest()) {
                TagLayout.Cell cell = TagLayout.Cell.of(tag.id);
                if (cell == null) {
                    continue;
                }
                double[] seen = mount.toRobot(tag.x, tag.y, tag.z);
                double cos = Math.cos(robot.heading);
                double sin = Math.sin(robot.heading);
                double fieldX = robot.x + seen[0] * cos - seen[1] * sin;
                double fieldY = robot.y + seen[0] * sin + seen[1] * cos;
                boolean up = cellUp(cell, tipped);
                samples.add(new double[] {Math.abs(fieldY - layout.pivotY), seen[2], up ? 1 : 0});
                sideError += fieldX - layout.place(tag.id, up).x;
                sideCount++;
            }
            telemetry.addData("Collecting", "%.1f s, %d sightings", timer.seconds(), samples.size());
            telemetry.update();
        }
        camera.close();

        double[] fit = layout.fitArmAndDrop(samples);
        String result;
        if (fit == null) {
            result = "not enough sightings: is the camera looking at a HIVE?";
        } else {
            result = String.format(Locale.US, "arm %.2f in (now %.2f), drop %.2f in (now %.2f) from %d sightings",
                    fit[0], layout.clusterArm, fit[1], layout.clusterDrop, samples.size());
            BaygoDashboard.suggest("Tags/clusterArm", Math.round(fit[0] * 100) / 100.0, "tag calibration");
            BaygoDashboard.suggest("Tags/clusterDrop", Math.round(fit[1] * 100) / 100.0, "tag calibration");
            BaygoDashboard.log("tag calibration: " + result);
        }
        String side = sideCount == 0 ? "-" : String.format(Locale.US,
                "%.2f in (large: check the camera yaw/left or the robot placement)", sideError / sideCount);
        while (opModeIsActive()) {
            telemetry.addData("Result", result);
            telemetry.addData("Average sideways tag error", side);
            telemetry.addLine("Apply the suggestions on the dashboard (Live tab), then Save on robot.");
            telemetry.update();
        }
    }

    /** At the match start red's NEAR and blue's FAR CELL are up; a TIP swaps them. */
    private static boolean cellUp(TagLayout.Cell cell, boolean tipped) {
        boolean upAtStart = cell == TagLayout.Cell.RED_NEAR || cell == TagLayout.Cell.BLUE_FAR;
        return upAtStart != tipped;
    }
}
