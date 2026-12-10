package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.localization.Localizer;
import com.baymax.baygo.localization.PinpointLocalizer;
import com.baymax.baygo.util.BaygoTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

/**
 * Step 2: checks the Pinpoint. Drive with gamepad 1 and watch the numbers:
 * forward makes X go up, strafing left makes Y go up, turning left makes the heading go up.
 * If one goes the wrong way, flip that pod's direction in BaygoConfig.PINPOINT.
 */
@TeleOp(name = "BAYGO 2 - Localization Test", group = "BAYGO Tuning")
public class LocalizationTest extends OpMode {
    private Follower follower;

    @Override
    public void init() {
        follower = BaygoConfig.createFollower(hardwareMap);
        follower.setStartingPose(Pose.ZERO);
    }

    @Override
    public void init_loop() {
        follower.update();
        BaygoDashboard.showFollower(follower);
        show();
    }

    @Override
    public void start() {
        follower.startTeleOpDrive();
    }

    @Override
    public void loop() {
        follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, true);
        follower.update();
        BaygoDashboard.showFollower(follower);
        if (gamepad1.aWasPressed()) {
            follower.setPose(Pose.ZERO);
        }
        show();
    }

    private void show() {
        telemetry.addLine("Forward: X up.  Strafe left: Y up.  Turn left: heading up.");
        telemetry.addLine("Spin 10 turns in place: X and Y should stay near 0 (else fix the pod offsets).");
        telemetry.addLine("Push 48 in along a tape measure: X should read 48 (else check the pod type).");
        telemetry.addLine("A: reset the pose to 0");
        Localizer localizer = follower.getLocalizer();
        if (localizer instanceof PinpointLocalizer) {
            PinpointLocalizer pinpoint = (PinpointLocalizer) localizer;
            telemetry.addData("Pinpoint", pinpoint.getStatus());
            telemetry.addData("bad reads", pinpoint.getBadReadCount());
        }
        BaygoTelemetry.addFollowerData(telemetry, follower);
    }
}
