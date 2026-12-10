package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.drive.MecanumConstants;
import com.baymax.baygo.drive.MecanumDrivetrain;
import com.baymax.baygo.drive.MecanumKinematics;
import com.baymax.baygo.localization.PinpointLocalizer;
import com.baymax.baygo.tuning.DriveDirectionCheck;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Step 1: checks motor names and directions.
 * By hand (robot lifted, wheels free): X/Y/A/B spin one wheel; every wheel must spin FORWARD.
 * Automatic (robot on the floor, a foot of space, odometry working): RB pushes each wheel alone
 * and the odometry tells which ones spin backwards; LB flips those in BaygoConfig.DRIVE at once
 * (saved on the robot). Copy Java on the dashboard puts it in the code.
 */
@TeleOp(name = "BAYGO 1 - Motor Directions", group = "BAYGO Tuning")
public class MotorDirectionTest extends OpMode {
    private static final double POWER = 0.3;

    private MecanumDrivetrain drivetrain;
    private PinpointLocalizer localizer;
    private DriveDirectionCheck check;
    private boolean checking;
    private String fixed = "";

    @Override
    public void init() {
        drivetrain = new MecanumDrivetrain(hardwareMap, BaygoConfig.DRIVE);
        try {
            localizer = new PinpointLocalizer(hardwareMap, BaygoConfig.PINPOINT);
        } catch (RuntimeException missing) {
            localizer = null;   // no Pinpoint: only the check by hand
        }
    }

    @Override
    public void loop() {
        if (checking) {
            if (gamepad1.bWasPressed()) {
                check.cancel();
                checking = false;
            } else if (check.update(getRuntime())) {
                checking = false;
            }
            telemetry.addLine("Automatic check running (B stops)...");
        } else {
            if (gamepad1.rightBumperWasPressed() && localizer != null) {
                check = new DriveDirectionCheck(localizer, drivetrain);
                check.start(getRuntime());
                checking = true;
                fixed = "";
            }
            if (gamepad1.leftBumperWasPressed() && check != null && !check.reversedWheels().isEmpty()) {
                fixed = flip(check.reversedWheels());
            }
            double[] powers = new double[4];
            if (gamepad1.x) {
                powers[MecanumKinematics.FRONT_LEFT] = POWER;
            }
            if (gamepad1.y) {
                powers[MecanumKinematics.FRONT_RIGHT] = POWER;
            }
            if (gamepad1.a) {
                powers[MecanumKinematics.BACK_LEFT] = POWER;
            }
            if (gamepad1.b) {
                powers[MecanumKinematics.BACK_RIGHT] = POWER;
            }
            if (gamepad1.dpad_up) {
                Arrays.fill(powers, POWER);
            }
            drivetrain.setWheelPowers(powers);
            telemetry.addLine("By hand (robot lifted): each wheel must spin FORWARD.");
            telemetry.addLine("X: front left    Y: front right    A: back left    B: back right");
            telemetry.addLine("D-pad up: all four (the robot would drive straight forward)");
            telemetry.addLine(localizer == null
                    ? "No Pinpoint: the automatic check needs the odometry."
                    : "RB: automatic check (robot on the floor, a foot of space around it)");
        }
        if (check != null) {
            for (String line : check.lines()) {
                telemetry.addLine(line);
            }
            if (!checking && !check.reversedWheels().isEmpty()) {
                telemetry.addLine("LB: flip " + check.reversedWheels() + " now (saved on the robot)");
            }
        }
        if (!fixed.isEmpty()) {
            telemetry.addData("Flipped", fixed);
            telemetry.addLine("Dashboard: Copy Java puts the new directions into BaygoConfig.DRIVE.");
        }
        telemetry.addData("battery (V)", "%.2f", drivetrain.getVoltage());
    }

    /** Flips the given wheels in BaygoConfig.DRIVE (MecanumDrivetrain applies it at once) and saves them. */
    private String flip(List<String> wheels) {
        MecanumConstants drive = BaygoConfig.DRIVE;
        List<String> done = new ArrayList<>();
        for (String wheel : wheels) {
            switch (wheel) {
                case "frontLeft":
                    drive.frontLeftDirection = other(drive.frontLeftDirection);
                    done.add("frontLeft " + drive.frontLeftDirection);
                    break;
                case "backLeft":
                    drive.backLeftDirection = other(drive.backLeftDirection);
                    done.add("backLeft " + drive.backLeftDirection);
                    break;
                case "frontRight":
                    drive.frontRightDirection = other(drive.frontRightDirection);
                    done.add("frontRight " + drive.frontRightDirection);
                    break;
                default:
                    drive.backRightDirection = other(drive.backRightDirection);
                    done.add("backRight " + drive.backRightDirection);
                    break;
            }
        }
        BaygoDashboard.tuning().touch();
        if (BaygoDashboard.tuning().getStorage() != null) {
            try {
                BaygoDashboard.tuning().saveGroup("Drive/");
            } catch (java.io.IOException e) {
                BaygoDashboard.log("could not save the drive directions: " + e.getMessage());
            }
        }
        BaygoDashboard.log("drive directions flipped: " + done);
        check = null;
        return done.toString();
    }

    private static DcMotorSimple.Direction other(DcMotorSimple.Direction direction) {
        return direction == DcMotorSimple.Direction.FORWARD ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    @Override
    public void stop() {
        if (drivetrain != null) {
            drivetrain.stop();
        }
    }
}
