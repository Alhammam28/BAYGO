package org.firstinspires.ftc.teamcode.baygo.examples;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.teleop.DriverInputs;
import com.baymax.baygo.teleop.Toggle;
import com.baymax.baygo.util.BaygoTelemetry;
import com.baymax.baygo.util.PoseStorage;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

/**
 * BAYGO TeleOp template: field-centric driving with heading hold, slow mode, aim at the goal,
 * and one-button auto-drive to the scoring pose. It starts from the pose the auto finished at.
 */
@TeleOp(name = "BAYGO Example TeleOp", group = "BAYGO")
public class ExampleTeleOp extends OpMode {
    private static final Pose SCORE = Pose.degrees(36, 60, 0);
    private static final Vector2d GOAL = new Vector2d(12, 132);

    private final Toggle fieldCentric = new Toggle(true);
    private final Toggle aimAtGoal = new Toggle(false);
    private Follower follower;
    private boolean autoDriving;

    @Override
    public void init() {
        follower = BaygoConfig.createFollower(hardwareMap);
        follower.setStartingPose(PoseStorage.currentPose);
        follower.setHeadingHold(true);
    }

    @Override
    public void start() {
        follower.startTeleOpDrive();
    }

    @Override
    public void loop() {
        follower.update();

        double forward = DriverInputs.shape(-gamepad1.left_stick_y, 0.05, 2);
        double left = DriverInputs.shape(-gamepad1.left_stick_x, 0.05, 2);
        double turn = DriverInputs.shape(-gamepad1.right_stick_x, 0.05, 2);
        boolean driverActive = forward != 0 || left != 0 || turn != 0;

        // A: drive to the scoring pose by itself. Touching a stick takes control back.
        if (gamepad1.aWasPressed()) {
            follower.followPath(follower.pathTo(SCORE));
            autoDriving = true;
        }
        if (autoDriving && (driverActive || !follower.isBusy())) {
            follower.startTeleOpDrive();
            autoDriving = false;
        }

        fieldCentric.update(gamepad1.backWasPressed());
        if (gamepad1.optionsWasPressed()) {
            follower.resetFieldCentricHeading();
        }
        if (aimAtGoal.update(gamepad1.yWasPressed())) {
            follower.faceTowards(GOAL);
        } else {
            follower.clearHeadingTarget();
        }

        follower.setTeleOpMaxPower(gamepad1.right_bumper ? 0.4 : 1.0);
        follower.setTeleOpDrive(forward, left, turn, !fieldCentric.get());

        telemetry.addData("drive (BACK)", fieldCentric.get() ? "field-centric" : "robot-centric");
        telemetry.addData("aim at goal (Y)", aimAtGoal.get());
        telemetry.addLine("A: auto-drive to SCORE | OPTIONS: reset field forward | RB: slow");
        BaygoTelemetry.addFollowerData(telemetry, follower);
    }

    @Override
    public void stop() {
        if (follower != null) {
            PoseStorage.currentPose = follower.getPose();
        }
    }
}
