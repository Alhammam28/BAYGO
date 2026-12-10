package org.firstinspires.ftc.teamcode.baygo.examples;

import com.baymax.baygo.actions.Action;
import com.baymax.baygo.actions.ActionRunner;
import com.baymax.baygo.actions.Actions;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.paths.PathBuilder;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.util.BaygoTelemetry;
import com.baymax.baygo.util.PoseStorage;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

/**
 * BAYGO autonomous template: score, pick up, park. The poses are examples in inches on a
 * 144 x 144 field with the origin in a corner; replace them with your BIOBUZZ poses and replace
 * the telemetry lines with your mechanisms. X during init switches alliance (mirrored poses).
 */
@Autonomous(name = "BAYGO Example Auto", group = "BAYGO")
public class ExampleAuto extends LinearOpMode {
    private static final double FIELD_SIZE = 144;
    private static final Pose START = Pose.degrees(9, 60, 0);
    private static final Pose SCORE = Pose.degrees(36, 60, 0);
    private static final Pose PICKUP_CONTROL = new Pose(48, 60);
    private static final Pose PICKUP = Pose.degrees(48, 30, -90);
    private static final Pose PARK = Pose.degrees(20, 30, 0);

    private boolean blue;

    @Override
    public void runOpMode() {
        Follower follower = BaygoConfig.createFollower(hardwareMap);
        follower.setStartingPose(pose(START));

        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) {
                blue = !blue;
                follower.setStartingPose(pose(START));
            }
            follower.update();
            telemetry.addData("alliance (X to switch)", blue ? "BLUE" : "RED");
            BaygoTelemetry.addFollowerData(telemetry, follower);
            telemetry.update();
        }

        PathChain toScore = new PathBuilder(pose(START))
                .lineTo(pose(SCORE))
                .build();
        PathChain toPickup = new PathBuilder(pose(SCORE))
                .curveTo(pose(PICKUP_CONTROL), pose(PICKUP)).tangentHeading()
                .atT(0.6, () -> telemetry.log().add("intake on"))
                .build();
        PathChain toPark = new PathBuilder(pose(PICKUP))
                .lineTo(pose(PARK))
                .build();

        Action routine = Actions.sequence(
                Actions.follow(follower, toScore),
                Actions.instant(() -> telemetry.log().add("score!")),
                Actions.waitSeconds(0.5),
                Actions.follow(follower, toPickup),
                Actions.waitSeconds(0.3),
                Actions.follow(follower, toPark));

        ActionRunner runner = new ActionRunner();
        runner.run(routine);
        while (opModeIsActive() && runner.isBusy()) {
            follower.update();
            runner.update();
            BaygoTelemetry.addFollowerData(telemetry, follower);
            telemetry.update();
        }
        PoseStorage.currentPose = follower.getPose();
    }

    /** Red poses as written; blue poses mirrored across the field. */
    private Pose pose(Pose red) {
        return blue ? red.mirrorY(FIELD_SIZE) : red;
    }
}
