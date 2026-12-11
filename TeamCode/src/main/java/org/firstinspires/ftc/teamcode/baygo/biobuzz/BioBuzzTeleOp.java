package org.firstinspires.ftc.teamcode.baygo.biobuzz;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.Baygo;
import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.teleop.ButtonEdges;
import com.baymax.baygo.util.Alliance;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.OperatorButtons;
import org.firstinspires.ftc.teamcode.baygo.RobotVision;
import org.firstinspires.ftc.teamcode.baygo.Shooter;

/**
 * BIOBUZZ TeleOp. gamepad1 drives (see BaygoRobot.drive). Spot buttons (BaygoConfig.CONTROLS):
 * gamepad1 A = drive to the shooting spot and lock there, B = PARK and lock, R3 = lock right here;
 * the same button again gives the robot back. While locked the sticks do nothing and every other
 * button works. gamepad2 runs the shooter (BaygoConfig.OPERATOR, all changeable):
 * A = flywheel on/off, right trigger = shoot (feeds once everything is ready, then keeps the volley
 * going), Y = auto-fire on/off (shoots by itself whenever a shot can score), left trigger = intake,
 * left bumper = reverse intake, X = the HIVE tipped. The turret always points at the upward CELL.
 * Both gamepads rumble when a shot becomes ready; PS4/PS5 lights show green ready, yellow getting
 * ready, red cannot score from here. With a webcam the AprilTags keep the pose and HIVE state right.
 * gamepad1 L3 swaps the chip: HEALTHCARE (normal) / KARATE (defense: let go of the sticks and the
 * robot plants itself). BAYMAX watches the robot: an Ow for every jam, block or shove, the pain
 * scale on the Driver Station, and a fist bump when the robot parks and locks.
 */
public abstract class BioBuzzTeleOp extends OpMode {
    private BaygoRobot robot;
    private Shooter shooter;
    private RobotVision vision;
    private boolean spinning;
    private boolean continuedFromAuto;

    protected abstract Alliance alliance();

    @Override
    public void init() {
        robot = BaygoConfig.createRobot(hardwareMap, alliance());
        shooter = new Shooter(hardwareMap, false);
        vision = new RobotVision(hardwareMap);
        continuedFromAuto = robot.continueFromAuto();
        if (!continuedFromAuto) {
            robot.setStartingPose(StartPosition.CELL_SIDE.pose(alliance()));
        }
        // BAYMAX looks after the shooter too: an Ow for every jam, a finding for a missing motor.
        Baymax baymax = robot.baymax();
        baymax.watch("Intake", shooter.getIntake());
        baymax.watch("Kicker", shooter.getKicker());
        baymax.watchMotors("Flywheel", shooter.getFlywheel().getMotors());
        baymax.watchMotors("Turret", shooter.getTurret().getMotors());
    }

    @Override
    public void init_loop() {
        if (gamepad1.yWasPressed()) {
            BaygoDashboard.nextBattery();   // battery book: which numbered battery is in
        }
        robot.update();
        telemetry.addLine(Baygo.banner());
        if (continuedFromAuto) {
            telemetry.addLine("Continuing from autonomous (pose and HIVE state).");
        } else {
            telemetry.addLine("No autonomous data: put the robot on the CELL_SIDE start ("
                    + StartPosition.CELL_SIDE.wallName(alliance()) + ").");
        }
        telemetry.addData("Camera", vision.status());
        telemetry.addData("Robot", robot.getPose());
        robot.addBattery(telemetry);
        // "Hello. I am BAYMAX..." and the robot's answer on the pain scale, with each finding.
        robot.baymax().addCheckup(telemetry);
    }

    @Override
    public void start() {
        robot.startTeleOp();
    }

    @Override
    public void loop() {
        robot.update();
        vision.update(robot);
        robot.drive(gamepad1, gamepad2);

        // Operator buttons: they keep working while the robot goes to or holds a spot.
        OperatorButtons keys = BaygoConfig.OPERATOR;
        ButtonEdges buttons = robot.getButtons();
        robot.useButton("flywheel", 2, keys.flywheel);
        robot.useButton("shoot", 2, keys.shoot);
        robot.useButton("auto-fire", 2, keys.autoFire);
        robot.useButton("intake", 2, keys.intake);
        robot.useButton("reverse intake", 2, keys.reverseIntake);
        robot.useButton("HIVE tipped (gamepad2)", 2, keys.hiveTipped);
        if (buttons.wasPressed(2, keys.flywheel)) {
            spinning = !spinning;
        }
        if (buttons.wasPressed(2, keys.hiveTipped)) {
            robot.hiveTipped();
        }
        if (buttons.wasPressed(2, keys.autoFire)) {
            BaygoConfig.READY.autoFire = !BaygoConfig.READY.autoFire;
        }
        shooter.track(robot, spinning);
        boolean trigger = buttons.isDown(2, keys.shoot);
        shooter.shoot(spinning && (trigger || BaygoConfig.READY.autoFire));
        shooter.feedback(gamepad1, gamepad2);
        if (buttons.isDown(2, keys.intake)) {
            shooter.intake(1);
        } else if (buttons.isDown(2, keys.reverseIntake)) {
            shooter.intake(-1);
        } else {
            shooter.intake(0);
        }

        ShotReadiness.Status shot = shooter.getReadiness();
        telemetry.addData("Shot", "%s%s", shot.ready ? "READY" : shot.reason,
                BaygoConfig.READY.autoFire ? "  [AUTO-FIRE ON]" : "");
        robot.addTelemetry(telemetry);
        telemetry.addData("Shooter", shooter.status());
        telemetry.addData("Camera", vision.status());
        telemetry.addLine("gamepad2: " + keys.help());
    }

    @Override
    public void stop() {
        if (shooter != null) {
            shooter.stop();
        }
        if (vision != null) {
            vision.close();
        }
    }
}
