package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.util.Alliance;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.Shooter;

/**
 * Step 6: calibrate flywheel speed against distance. Start on the red CELL_SIDE spot (audience
 * wall). gamepad1 drives (A = go to the shooting spot). gamepad2: A flywheel on/off, D-pad up/down
 * +/-50 rpm, D-pad right/left +/-200 rpm, right trigger = shoot, Y = save this distance and speed.
 * Do 4 to 6 distances, then copy the printed line into BaygoConfig.SHOT.
 */
@TeleOp(name = "BAYGO 6 - Shot Tuner", group = "BAYGO Tuning")
public class ShotTuner extends OpMode {
    private BaygoRobot robot;
    private Shooter shooter;
    private double rpm = Shooter.defaultRpm;
    private boolean spinning;
    private String lastSaved = "-";

    @Override
    public void init() {
        robot = BaygoConfig.createRobot(hardwareMap, Alliance.RED);
        shooter = new Shooter(hardwareMap, true);
        robot.setStartingPose(StartPosition.CELL_SIDE.pose(Alliance.RED));
    }

    @Override
    public void start() {
        robot.startTeleOp();
    }

    @Override
    public void loop() {
        robot.update();
        robot.drive(gamepad1);

        if (gamepad2.aWasPressed()) {
            spinning = !spinning;
        }
        if (gamepad2.dpadUpWasPressed()) {
            rpm += 50;
        }
        if (gamepad2.dpadDownWasPressed()) {
            rpm -= 50;
        }
        if (gamepad2.dpadRightWasPressed()) {
            rpm += 200;
        }
        if (gamepad2.dpadLeftWasPressed()) {
            rpm -= 200;
        }
        rpm = Math.max(0, rpm);
        shooter.trackAtRpm(robot, spinning ? rpm : 0);
        shooter.feed(spinning && gamepad2.right_trigger > 0.5);

        if (gamepad2.yWasPressed()) {
            double distance = Math.round(robot.distanceToHive());
            BaygoConfig.SHOT.speed(distance, rpm);
            BaygoConfig.registerShotTable();
            lastSaved = String.format(java.util.Locale.US, "%.0f in -> %.0f rpm", distance, rpm);
        }

        telemetry.addData("Distance to HIVE (in)", "%.1f", robot.distanceToHive());
        telemetry.addData("Flywheel (rpm)", "%.0f  %s", rpm, spinning ? "ON" : "off (gamepad2 A)");
        telemetry.addData("Shot", robot.shootingAdvice());
        telemetry.addData("Last saved", lastSaved);
        telemetry.addLine("Paste into BaygoConfig.SHOT:");
        telemetry.addLine(BaygoConfig.SHOT.speedTable.toJavaCode());
        telemetry.addData("Shooter", shooter.status());
    }

    @Override
    public void stop() {
        shooter.stop();
    }
}
