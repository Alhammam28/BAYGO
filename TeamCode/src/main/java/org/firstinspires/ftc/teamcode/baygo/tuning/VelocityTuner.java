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
 * Step 3: measures top speed forward and sideways. Gives FOLLOWER.maxVelocity and
 * DRIVE.strafeMultiplier. Needs 48 in of clear space in front of and to the left of the robot.
 */
@TeleOp(name = "BAYGO 3 - Velocity Tuner", group = "BAYGO Tuning")
public class VelocityTuner extends LinearOpMode {
    private static final double DISTANCE = 48;
    private static final double MAX_SECONDS = 3;

    private MecanumDrivetrain drivetrain;
    private PinpointLocalizer localizer;

    @Override
    public void runOpMode() {
        drivetrain = new MecanumDrivetrain(hardwareMap, BaygoConfig.DRIVE);
        localizer = new PinpointLocalizer(hardwareMap, BaygoConfig.PINPOINT);
        double forwardSpeed = Double.NaN;
        double strafeSpeed = Double.NaN;

        while (opModeInInit()) {
            telemetry.addLine("Needs 48 in of space in front of AND to the left of the robot.");
            telemetry.addLine("Press START, then A (forward run) and B (strafe run).");
            telemetry.update();
        }

        while (opModeIsActive()) {
            localizer.update();
            if (gamepad1.aWasPressed()) {
                forwardSpeed = measureTopSpeed(true);
            }
            if (gamepad1.bWasPressed()) {
                strafeSpeed = measureTopSpeed(false);
            }
            telemetry.addLine("A: full power forward.   B: full power strafe left.");
            telemetry.addData("forward top speed (in/s)", "%.1f", forwardSpeed);
            telemetry.addData("strafe top speed (in/s)", "%.1f", strafeSpeed);
            if (!Double.isNaN(forwardSpeed)) {
                BaygoConfig.FOLLOWER.maxVelocity = forwardSpeed;
                telemetry.addData("-> FOLLOWER maxVelocity", "%.1f", forwardSpeed);
            }
            if (!Double.isNaN(forwardSpeed) && !Double.isNaN(strafeSpeed) && strafeSpeed > 1) {
                double multiplier = forwardSpeed / strafeSpeed;
                BaygoConfig.DRIVE.strafeMultiplier = multiplier;
                telemetry.addData("-> DRIVE strafeMultiplier", "%.3f", multiplier);
            }
            telemetry.addLine("Applied until the app restarts. Copy the values into BaygoConfig.");
            telemetry.update();
        }
        drivetrain.stop();
    }

    private double measureTopSpeed(boolean forward) {
        localizer.update();
        Pose start = localizer.getPose();
        double topSpeed = 0;
        ElapsedTime timer = new ElapsedTime();
        drivetrain.setWheelPowers(forward ? MecanumKinematics.mix(1, 0, 0) : MecanumKinematics.mix(0, 1, 0));
        while (opModeIsActive() && timer.seconds() < MAX_SECONDS) {
            localizer.update();
            Pose pose = localizer.getPose();
            if (pose.distanceTo(start) >= DISTANCE) {
                break;
            }
            Pose velocity = localizer.getVelocity();
            Vector2d robotVelocity = new Vector2d(velocity.x, velocity.y).rotate(-pose.heading);
            topSpeed = Math.max(topSpeed, forward ? robotVelocity.x : robotVelocity.y);
        }
        drivetrain.stop();
        ElapsedTime settle = new ElapsedTime();
        while (opModeIsActive() && settle.seconds() < 1.5) {
            localizer.update();
        }
        return topSpeed;
    }
}
