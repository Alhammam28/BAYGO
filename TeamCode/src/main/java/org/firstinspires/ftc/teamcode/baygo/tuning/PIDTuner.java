package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.util.BaygoTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.util.Locale;

/**
 * Step 5: live PID tuning. Easiest with the BAYGO Dashboard (http://192.168.43.1:8099): change the
 * "Follower" gains there and watch the "Follower" graph. Without a laptop: D-pad left/right picks a
 * value, up/down changes it by 10%. The robot holds its start pose; push it and watch it come back.
 * A: 48 in line out and back.  B: S-curve out and back.  Y: 24 in square.  X: hold here.
 */
@TeleOp(name = "BAYGO 5 - PID Tuner", group = "BAYGO Tuning")
public class PIDTuner extends OpMode {
    private static final String[] NAMES = {
            "translational P", "translational D", "translational F",
            "heading P", "heading D", "heading F",
            "drive P", "drive F",
            "braking strength", "centripetal scaling"
    };
    private static final double STEP = 1.1;
    private static final Pose HOME = Pose.ZERO;

    private Follower follower;
    private int selected;

    @Override
    public void init() {
        follower = BaygoConfig.createFollower(hardwareMap);
        follower.setStartingPose(HOME);
    }

    @Override
    public void start() {
        follower.holdPoint(HOME);
    }

    @Override
    public void loop() {
        follower.update();
        BaygoDashboard.showFollower(follower);

        if (gamepad1.dpadRightWasPressed()) {
            selected = (selected + 1) % NAMES.length;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            selected = (selected + NAMES.length - 1) % NAMES.length;
        }
        if (gamepad1.dpadUpWasPressed()) {
            change(STEP);
        }
        if (gamepad1.dpadDownWasPressed()) {
            change(1 / STEP);
        }

        boolean home = follower.getPose().distanceTo(HOME) < 6;
        if (!follower.isBusy()) {
            if (gamepad1.aWasPressed()) {
                follower.followPath(follower.pathTo(home ? new Pose(48, 0, 0) : HOME));
            } else if (gamepad1.bWasPressed()) {
                follower.followPath(home
                        ? follower.pathBuilder().curveTo(new Pose(24, 0), new Pose(24, 24), new Pose(48, 24, 0)).build()
                        : follower.pathBuilder().curveTo(new Pose(24, 24), new Pose(24, 0), HOME).build());
            } else if (gamepad1.yWasPressed() && home) {
                follower.followPath(follower.pathBuilder()
                        .lineTo(new Pose(24, 0, 0))
                        .lineTo(new Pose(24, 24, 0))
                        .lineTo(new Pose(0, 24, 0))
                        .lineTo(HOME)
                        .build());
            } else if (gamepad1.xWasPressed()) {
                follower.holdPoint(follower.getPose());
            }
        }

        telemetry.addLine("A line | B S-curve | Y square | X hold here | D-pad: pick and change");
        FollowerConstants constants = BaygoConfig.FOLLOWER;
        double[] values = {
                constants.translational.p, constants.translational.d, constants.translational.f,
                constants.heading.p, constants.heading.d, constants.heading.f,
                constants.drive.p, constants.drive.f,
                constants.brakingStrength, constants.centripetalScaling
        };
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine(String.format(Locale.US, "%s %s = %.4f", i == selected ? ">>" : "  ", NAMES[i], values[i]));
        }
        telemetry.addLine("Changes last until the app restarts. Dashboard: Save on robot / Copy Java.");
        BaygoTelemetry.addFollowerData(telemetry, follower);
    }

    private void change(double factor) {
        FollowerConstants constants = BaygoConfig.FOLLOWER;
        switch (selected) {
            case 0:
                constants.translational.p = scaled(constants.translational.p, factor);
                break;
            case 1:
                constants.translational.d = scaled(constants.translational.d, factor);
                break;
            case 2:
                constants.translational.f = scaled(constants.translational.f, factor);
                break;
            case 3:
                constants.heading.p = scaled(constants.heading.p, factor);
                break;
            case 4:
                constants.heading.d = scaled(constants.heading.d, factor);
                break;
            case 5:
                constants.heading.f = scaled(constants.heading.f, factor);
                break;
            case 6:
                constants.drive.p = scaled(constants.drive.p, factor);
                break;
            case 7:
                constants.drive.f = scaled(constants.drive.f, factor);
                break;
            case 8:
                constants.brakingStrength = scaled(constants.brakingStrength, factor);
                break;
            default:
                constants.centripetalScaling = scaled(constants.centripetalScaling, factor);
                break;
        }
    }

    /** Multiplies a value; a value of zero restarts from a small number so it can grow again. */
    private static double scaled(double value, double factor) {
        if (value == 0) {
            return factor > 1 ? 0.001 : 0;
        }
        return value * factor;
    }
}
