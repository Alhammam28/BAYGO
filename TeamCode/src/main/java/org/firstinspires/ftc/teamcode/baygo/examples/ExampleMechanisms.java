package org.firstinspires.ftc.teamcode.baygo.examples;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.ServoModel;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.ServoMechanism;
import com.baymax.baygo.mechanisms.StallGuard;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Any mechanism in a few lines: a lift with two motors (one mounted mirrored), an intake with two
 * rollers that turn opposite ways, a double shooter and a servo wrist in degrees. Pick the motors
 * and servos from the catalog (MotorModel, ServoModel) and BAYGO works out the ticks, the pulse
 * range and a starting kV. Change the names to yours; missing motors and servos are skipped.
 * Everything is also on the dashboard ("ExampleLift", "ExampleIntake", "ExampleShooter",
 * "ExampleWrist"), and the Hardware tab shows what each one can do.
 * gamepad2: A / B / Y lift bottom / middle / top, left stick lift by hand, RT intake, LT spit out,
 * X shooter on/off, D-pad left / up / right wrist at -60 / 0 / 90 degrees.
 */
@TeleOp(name = "BAYGO Example Mechanisms", group = "BAYGO")
public class ExampleMechanisms extends OpMode {
    /** Two 312 rpm motors on a 1.5 in spool: positions in inches. */
    public static final PositionMechanism.Config LIFT = new PositionMechanism.Config()
            .motor("liftLeft", DcMotorSimple.Direction.FORWARD)
            .motor("liftRight", DcMotorSimple.Direction.REVERSE)   // mounted mirrored: turns the other way
            .spool(MotorModel.GOBILDA_312_RPM, 1, 1.5)
            .limits(0, 30)
            .pidf(0.15, 0, 0.008, 0.03)      // power per inch of error, damping, push past friction
            .elevator(0.1)                   // power that holds it up (BAYGO 13 measures it)
            .profile(30, 120);               // smooth moves: in/s and in/s^2

    /** Two 1150 rpm rollers facing each other: speed control holds the RPM when a ball loads them. */
    public static final VelocityMechanism.Config INTAKE = new VelocityMechanism.Config()
            .motor("intakeLeft", DcMotorSimple.Direction.FORWARD)
            .motor("intakeRight", DcMotorSimple.Direction.REVERSE)
            .model(MotorModel.GOBILDA_1150_RPM, 1)   // ticks and a starting kV (1 / 1150 rpm)
            .velocity(900)                   // run(1) holds 900 rpm (or .power(1.0) for plain power)
            .feedforward(0.03, 1.0 / 1150, 0)
            .pid(0.002, 0, 0)
            .pushBack(true);

    /** Two bare 6000 rpm motors on one shooter wheel. */
    public static final VelocityMechanism.Config SHOOTER = new VelocityMechanism.Config()
            .motor("shooterTop", DcMotorSimple.Direction.FORWARD)
            .motor("shooterBottom", DcMotorSimple.Direction.REVERSE)
            .model(MotorModel.GOBILDA_6000_RPM, 1)
            .velocity(3500)
            .feedforward(0.03, 1.0 / 5800, 0)
            .pid(0.0006, 0, 0)
            .brake(false);                   // a flywheel coasts down

    /** An Axon MINI+ wrist: the whole 355 degree travel, kept between -90 and 120 degrees, smooth moves. */
    public static final ServoMechanism.Config WRIST = new ServoMechanism.Config()
            .servo("wrist")
            .model(ServoModel.AXON_MINI_PLUS)
            .limits(-90, 120)
            .maxSpeed(300);                  // degrees per second

    private final StallGuard intakeGuard = new StallGuard();
    private ServoMechanism wrist;
    private PositionMechanism lift;
    private VelocityMechanism intake;
    private VelocityMechanism shooter;
    private boolean shooterOn;

    @Override
    public void init() {
        BaygoDashboard.tune("ExampleLift", "ExampleMechanisms.LIFT", LIFT);
        BaygoDashboard.tune("ExampleIntake", "ExampleMechanisms.INTAKE", INTAKE);
        BaygoDashboard.tune("ExampleShooter", "ExampleMechanisms.SHOOTER", SHOOTER);
        BaygoDashboard.tune("ExampleWrist", "ExampleMechanisms.WRIST", WRIST);
        BaygoDashboard.part("Example wrist", WRIST);
        wrist = new ServoMechanism(hardwareMap, WRIST);
        lift = new PositionMechanism(hardwareMap, LIFT);
        intake = new VelocityMechanism(hardwareMap, INTAKE).setJamGuard(intakeGuard);
        shooter = new VelocityMechanism(hardwareMap, SHOOTER);
    }

    @Override
    public void start() {
        lift.hold();   // holds where it is (the hub keeps the encoder count from the auto)
    }

    @Override
    public void loop() {
        if (gamepad2.aWasPressed()) {
            lift.setTarget(0);
        }
        if (gamepad2.bWasPressed()) {
            lift.setTarget(12);
        }
        if (gamepad2.yWasPressed()) {
            lift.setTarget(25);
        }
        lift.manual(-gamepad2.left_stick_y);
        intake.run(gamepad2.right_trigger > 0.3 ? 1 : gamepad2.left_trigger > 0.3 ? -1 : 0);
        if (gamepad2.xWasPressed()) {
            shooterOn = !shooterOn;
        }
        shooter.run(shooterOn ? 1 : 0);
        if (gamepad2.dpadLeftWasPressed()) {
            wrist.setAngle(-60);
        }
        if (gamepad2.dpadUpWasPressed()) {
            wrist.setAngle(0);
        }
        if (gamepad2.dpadRightWasPressed()) {
            wrist.setAngle(90);
        }

        lift.update();
        intake.update();
        shooter.update();
        wrist.update();

        telemetry.addData("Lift", lift.status());
        telemetry.addData("Intake", intake.status());
        telemetry.addData("Shooter", "%s%s", shooter.status(), shooter.isAtSpeed() ? "  READY" : "");
        telemetry.addData("Wrist", wrist.status());
        lift.show("lift");
        intake.show("intake");
        shooter.show("shooter");
    }

    @Override
    public void stop() {
        if (lift != null) {
            lift.stop();
            intake.stop();
            shooter.stop();
        }
    }
}
