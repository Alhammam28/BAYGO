package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.tuning.LockAutoTuner;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

/**
 * Auto-tune for the spot lock: how hard the robot pushes back when another robot shoves it off a
 * spot button's spot. The robot rocks forward and back a couple of inches, then turns left and
 * right a few degrees; the swing gives lock gains measured on this robot. They go to the dashboard
 * as suggestions for Follower lockTranslational and lockHeading (Live tab, "Suggestions": Apply,
 * then Save on robot). X locks the robot where it stands with the current values: push it by hand
 * to feel them. Needs about 12 in of clear floor all around the robot.
 */
@TeleOp(name = "BAYGO 12 - Auto-Tune Lock", group = "BAYGO Tuning")
public class AutoTuneLock extends LinearOpMode {
    @Tune(min = 0.1, max = 0.6, step = 0.01, help = "Power for rocking forward and back: enough to move the robot, not much more")
    public static double drivePower = 0.25;
    @Tune(min = 0.1, max = 0.6, step = 0.01, help = "Power for turning left and right")
    public static double turnPower = 0.25;
    @Tune(min = 2, max = 24, step = 1, help = "Stop if the robot moves further than this (inches)")
    public static double maxTravel = 10;

    private Follower follower;
    private double worstOffset;
    private double worstTurn;

    @Override
    public void runOpMode() {
        follower = BaygoConfig.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72, 72, 0));
        BaygoDashboard.tuneStatics("LockTune", "AutoTuneLock", AutoTuneLock.class);

        while (opModeInInit()) {
            telemetry.addLine("Auto-Tune Lock: about 12 in of clear floor all around the robot.");
            telemetry.addLine("Press START, then A to tune (5 to 15 s, B stops).");
            telemetry.addLine("X: lock where it stands with the current lock values - push it by hand to feel them.");
            telemetry.update();
        }
        String result = "-";
        boolean trying = false;
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                trying = false;
                result = tune();
            }
            if (gamepad1.xWasPressed()) {
                trying = !trying;
                if (trying) {
                    follower.lockHere();
                    worstOffset = 0;
                    worstTurn = 0;
                } else {
                    follower.breakFollowing();
                }
            }
            follower.update();
            BaygoDashboard.showFollower(follower);
            telemetry.addLine("A: tune.   X: " + (trying ? "release the lock" : "lock here and push it by hand"));
            telemetry.addData("result", result);
            if (trying) {
                Pose target = follower.getHoldTarget();
                Pose pose = follower.getPose();
                double offset = pose.distanceTo(target);
                double turned = Math.toDegrees(Math.abs(MathUtil.angleDifference(target.heading, pose.heading)));
                worstOffset = Math.max(worstOffset, offset);
                worstTurn = Math.max(worstTurn, turned);
                telemetry.addData("pushed off", "%.2f in, %.1f deg (worst %.2f in, %.1f deg)",
                        offset, turned, worstOffset, worstTurn);
                BaygoDashboard.put("lockTune/offInches", offset);
                BaygoDashboard.put("lockTune/offDegrees", turned);
            }
            telemetry.addLine("Suggestions appear on the dashboard (Live tab): Apply, then Save on robot.");
            telemetry.update();
        }
        follower.breakFollowing();
    }

    private String tune() {
        follower.breakFollowing();
        LockAutoTuner tuner = new LockAutoTuner(follower.getLocalizer(), follower.getDrivetrain());
        tuner.drivePower = drivePower;
        tuner.turnPower = turnPower;
        tuner.maxTravel = maxTravel;
        ElapsedTime timer = new ElapsedTime();
        tuner.start(timer.seconds());
        LockAutoTuner.Phase phase = tuner.getPhase();
        while (opModeIsActive() && phase != LockAutoTuner.Phase.DONE && phase != LockAutoTuner.Phase.FAILED) {
            if (gamepad1.bWasPressed()) {
                tuner.cancel();
                break;
            }
            phase = tuner.update(timer.seconds());
            telemetry.addData("Auto-Tune Lock", "%s: %s", phase, tuner.getMessage());
            telemetry.addLine("B: stop");
            telemetry.update();
        }
        tuner.cancel();
        follower.getDrivetrain().stop();
        if (tuner.getPhase() != LockAutoTuner.Phase.DONE) {
            return tuner.getMessage();
        }
        double[] drive = tuner.translationalGains();
        double[] turn = tuner.headingGains();
        BaygoDashboard.log("lock auto-tune: " + tuner.summary());
        BaygoDashboard.suggest("Follower/lockTranslational/p", round(drive[0], 3), "lock auto-tune, power per inch");
        BaygoDashboard.suggest("Follower/lockTranslational/i", round(drive[1], 3), "lock auto-tune: pulls back against a steady push");
        BaygoDashboard.suggest("Follower/lockTranslational/d", round(drive[2], 4), "lock auto-tune: damping");
        BaygoDashboard.suggest("Follower/lockHeading/p", round(turn[0], 2), "lock auto-tune, power per radian");
        BaygoDashboard.suggest("Follower/lockHeading/i", round(turn[1], 2), "lock auto-tune");
        BaygoDashboard.suggest("Follower/lockHeading/d", round(turn[2], 3), "lock auto-tune: damping");
        return tuner.summary();
    }

    private static double round(double value, int digits) {
        double scale = Math.pow(10, digits);
        return Math.round(value * scale) / scale;
    }
}
