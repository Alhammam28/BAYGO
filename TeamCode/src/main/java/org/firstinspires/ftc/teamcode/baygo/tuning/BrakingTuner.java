package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.drive.MecanumDrivetrain;
import com.baymax.baygo.drive.MecanumKinematics;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

/**
 * Step 4: measures how fast the robot slows down by itself at zero power (brake mode). Gives
 * FOLLOWER.brakingDeceleration. A drives forward, B drives backward, so you can alternate them
 * without carrying the robot back. Needs about 60 in of clear space.
 */
@TeleOp(name = "BAYGO 4 - Braking Tuner", group = "BAYGO Tuning")
public class BrakingTuner extends LinearOpMode {
    private static final double SPEED_UP_DISTANCE = 36;
    private static final double MAX_SECONDS = 2.5;

    private MecanumDrivetrain drivetrain;
    private PinpointLocalizer localizer;

    @Override
    public void runOpMode() {
        drivetrain = new MecanumDrivetrain(hardwareMap, BaygoConfig.DRIVE);
        localizer = new PinpointLocalizer(hardwareMap, BaygoConfig.PINPOINT);
        double total = 0;
        int runs = 0;
        double last = Double.NaN;

        while (opModeInInit()) {
            telemetry.addLine("Needs about 60 in of space. Press START, then A (forward) or B (backward).");
            telemetry.update();
        }

        while (opModeIsActive()) {
            localizer.update();
            boolean forwardRun = gamepad1.aWasPressed();
            boolean backwardRun = gamepad1.bWasPressed();
            if (forwardRun || backwardRun) {
                last = measureDeceleration(forwardRun);
                if (!Double.isNaN(last)) {
                    total += last;
                    runs++;
                    BaygoConfig.FOLLOWER.brakingDeceleration = total / runs;
                }
            }
            telemetry.addLine("A: forward run.   B: backward run.   Do 3 to 4 runs.");
            telemetry.addData("last run (in/s^2)", "%.1f", last);
            telemetry.addData("runs", runs);
            if (runs > 0) {
                telemetry.addData("-> FOLLOWER brakingDeceleration", "%.1f", total / runs);
            }
            telemetry.addLine("Applied until the app restarts. Copy the value into BaygoConfig.");
            telemetry.update();
        }
        drivetrain.stop();
    }

    private double measureDeceleration(boolean forward) {
        localizer.update();
        Pose start = localizer.getPose();
        double direction = forward ? 1 : -1;
        ElapsedTime timer = new ElapsedTime();
        drivetrain.setWheelPowers(MecanumKinematics.mix(direction, 0, 0));
        while (opModeIsActive() && timer.seconds() < MAX_SECONDS
                && localizer.getPose().distanceTo(start) < SPEED_UP_DISTANCE) {
            localizer.update();
        }
        Pose brakeStart = localizer.getPose();
        double speed = Math.abs(robotForwardSpeed());
        drivetrain.stop();

        ElapsedTime braking = new ElapsedTime();
        while (opModeIsActive() && braking.seconds() < 2) {
            localizer.update();
            if (braking.seconds() > 0.1 && Math.abs(robotForwardSpeed()) < 0.5) {
                break;
            }
        }
        double distance = localizer.getPose().distanceTo(brakeStart);
        if (distance < 0.5 || speed < 5) {
            return Double.NaN;
        }
        return speed * speed / (2 * distance);
    }

    private double robotForwardSpeed() {
        Pose velocity = localizer.getVelocity();
        return new Vector2d(velocity.x, velocity.y).rotate(-localizer.getPose().heading).x;
    }
}
