package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.drive.MecanumDrivetrain;
import com.baymax.baygo.drive.MecanumKinematics;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.PinpointLocalizer;
import com.baymax.baygo.tuning.DriveCharacterization;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

/**
 * Auto-tune for the drivetrain: one full-power run forward (A) and one sideways (B), each followed
 * by a stop. It measures top speed, how fast the robot gets there and how hard it brakes, then
 * puts suggestions on the dashboard (Live tab, "Suggestions": Apply, then Save on robot) for
 * Follower maxVelocity and brakingDeceleration, Drive strafeMultiplier and the Simulator, so the
 * planner, Visualizer and practice drive like the real R2. Needs about 72 in of clear floor.
 */
@TeleOp(name = "BAYGO 8 - Auto-Tune Drive", group = "BAYGO Tuning")
public class AutoTuneDrive extends LinearOpMode {
    private static final double RUN_DISTANCE = 54;
    private static final double MAX_SECONDS = 3;

    private MecanumDrivetrain drivetrain;
    private PinpointLocalizer localizer;
    private DriveCharacterization forward;
    private DriveCharacterization strafe;

    @Override
    public void runOpMode() {
        drivetrain = new MecanumDrivetrain(hardwareMap, BaygoConfig.DRIVE);
        localizer = new PinpointLocalizer(hardwareMap, BaygoConfig.PINPOINT);

        while (opModeInInit()) {
            telemetry.addLine("Auto-Tune Drive: needs about 72 in of space in front of AND to the left of the robot.");
            telemetry.addLine("Press START, then A (forward run) and B (sideways run, to the left).");
            telemetry.update();
        }
        while (opModeIsActive()) {
            localizer.update();
            if (gamepad1.aWasPressed()) {
                forward = measure(true);
                suggest();
            }
            if (gamepad1.bWasPressed()) {
                strafe = measure(false);
                suggest();
            }
            telemetry.addLine("A: forward run.   B: sideways run.   Results go to the dashboard (Suggestions).");
            telemetry.addData("forward", forward == null ? "-" : forward.summary());
            telemetry.addData("sideways", strafe == null ? "-" : strafe.summary());
            telemetry.update();
        }
        drivetrain.stop();
    }

    /** Full power along one robot direction, then zero power until stopped. */
    private DriveCharacterization measure(boolean forwardRun) {
        DriveCharacterization result = new DriveCharacterization();
        localizer.update();
        Pose start = localizer.getPose();
        Vector2d along = forwardRun
                ? new Vector2d(Math.cos(start.heading), Math.sin(start.heading))
                : new Vector2d(-Math.sin(start.heading), Math.cos(start.heading));
        ElapsedTime timer = new ElapsedTime();
        drivetrain.setWheelPowers(forwardRun ? MecanumKinematics.mix(1, 0, 0) : MecanumKinematics.mix(0, 1, 0));
        while (opModeIsActive() && timer.seconds() < MAX_SECONDS) {
            localizer.update();
            double distance = distanceAlong(start, along);
            result.addDriving(timer.seconds(), distance);
            if (distance >= RUN_DISTANCE) {
                break;
            }
        }
        drivetrain.stop();
        double brakeStart = timer.seconds();
        while (opModeIsActive() && timer.seconds() - brakeStart < 2) {
            localizer.update();
            result.addBraking(timer.seconds(), distanceAlong(start, along));
            Pose velocity = localizer.getVelocity();
            if (timer.seconds() - brakeStart > 0.15 && Math.hypot(velocity.x, velocity.y) < 0.5) {
                break;
            }
        }
        ElapsedTime settle = new ElapsedTime();
        while (opModeIsActive() && settle.seconds() < 0.5) {
            localizer.update();
        }
        BaygoDashboard.log((forwardRun ? "forward run: " : "sideways run: ") + result.summary());
        return result;
    }

    private double distanceAlong(Pose start, Vector2d direction) {
        Pose pose = localizer.getPose();
        return (pose.x - start.x) * direction.x + (pose.y - start.y) * direction.y;
    }

    private void suggest() {
        if (forward != null) {
            double top = forward.topSpeed();
            double response = forward.timeConstant();
            double braking = forward.brakingDeceleration();
            if (valid(top)) {
                BaygoDashboard.suggest("Follower/maxVelocity", round(top, 1), "measured top speed, in/s");
                BaygoDashboard.suggest("Simulator/topSpeed", round(top, 1), "so simulations drive like R2");
            }
            if (valid(response)) {
                BaygoDashboard.suggest("Simulator/responseTime", round(Math.max(0.05, Math.min(1.5, response)), 2),
                        "seconds to 63 % of top speed");
            }
            if (valid(braking)) {
                BaygoDashboard.suggest("Follower/brakingDeceleration", round(braking, 1), "measured stop, in/s^2");
            }
        }
        if (forward != null && strafe != null) {
            double top = forward.topSpeed();
            double side = strafe.topSpeed();
            if (valid(top) && valid(side) && side > 1) {
                BaygoDashboard.suggest("Drive/strafeMultiplier", round(top / side, 3), "forward / sideways speed");
                BaygoDashboard.suggest("Simulator/strafeEfficiency", round(Math.max(0.3, Math.min(1, side / top)), 2),
                        "sideways / forward speed");
            }
        }
    }

    private static boolean valid(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value) && value > 0;
    }

    private static double round(double value, int decimals) {
        double scale = Math.pow(10, decimals);
        return Math.round(value * scale) / scale;
    }
}
