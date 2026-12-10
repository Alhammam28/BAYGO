package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.Baygo;
import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.baymax.CareReport;
import com.baymax.baygo.baymax.FistBump;
import com.baymax.baygo.baymax.PainScale;
import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.localization.PinpointLocalizer;
import com.baymax.baygo.mechanisms.Flywheel;
import com.baymax.baygo.mechanisms.Turret;
import com.baymax.baygo.util.Checklist;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.RobotVision;
import org.firstinspires.ftc.teamcode.baygo.Shooter;

import java.util.Locale;

/**
 * Pre-match self test: battery, every device, odometry standing still, flywheel spin-up, turret
 * move, intake and kicker current, camera and dashboard, with PASS/WARN/FAIL on the Driver
 * Station and the dashboard (Live tab, checklist). The drive wheels only spin when A was pressed
 * during INIT (put the robot on a stand for that). Take the balls out: the kicker turns briefly.
 * BAYMAX rates the result on the pain scale; when it is done, press A to say "I am satisfied with
 * my care" and get a fist bump.
 */
@TeleOp(name = "BAYGO Self Test", group = "BAYGO")
public class SelfTest extends LinearOpMode {
    private static final String[] DRIVE = {
            BaygoConfig.Names.FRONT_LEFT, BaygoConfig.Names.BACK_LEFT,
            BaygoConfig.Names.FRONT_RIGHT, BaygoConfig.Names.BACK_RIGHT};
    private static final double TEST_RPM = 3000;

    private Checklist checks;
    private boolean finished;
    private boolean satisfied;

    @Override
    public void runOpMode() {
        boolean wheelTest = false;
        BaygoDashboard.clearChecklist();
        checks = new Checklist("Pre-match self test");
        String[] names = {"Battery", "Drive motors", "Pinpoint", "Odometry still", "Flywheel", "Turret",
                "Intake", "Kicker", "Gate", "Shot table", "Camera", "Dashboard"};
        for (String name : names) {
            checks.add(name);
        }
        while (opModeInInit()) {
            if (gamepad1.aWasPressed()) {
                wheelTest = !wheelTest;
            }
            telemetry.addLine(Baygo.banner());
            telemetry.addLine(Baymax.HELLO);
            telemetry.addLine("BAYGO Self Test: take the balls out, keep hands clear of the shooter.");
            telemetry.addData("[A] Spin each drive wheel", wheelTest ? "YES (robot on a stand!)" : "no");
            telemetry.addLine("Press START.");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        checkBattery();
        show();
        checkDrive(wheelTest);
        show();
        checkOdometry();
        show();
        checkFlywheel();
        show();
        checkTurret();
        show();
        checkRoller("Intake", BaygoConfig.Names.INTAKE, BaygoConfig.INTAKE_GUARD.stallCurrent);
        show();
        checkRoller("Kicker", BaygoConfig.Names.KICKER, BaygoConfig.KICKER_GUARD.stallCurrent);
        show();
        checkGate();
        checkShotTable();
        show();
        checkCamera();
        checkDashboard();
        finished = true;
        BaygoDashboard.log(Baymax.SCAN_COMPLETE + " " + Baymax.fromChecklist(checks, getRuntime()).summary());

        while (opModeIsActive()) {
            if (!satisfied && gamepad1.aWasPressed()) {
                // "I am satisfied with my care." Ba-la-la-la-la.
                satisfied = true;
                FistBump.play(gamepad1, gamepad2);
                BaygoDashboard.fistBump();
                BaygoDashboard.log(Baymax.SATISFIED);
            }
            show();
            sleep(100);
        }
    }

    private void show() {
        telemetry.addLine(checks.allPassed() ? "READY FOR THE MATCH" : "CHECK THE ITEMS BELOW");
        CareReport care = Baymax.fromChecklist(checks, getRuntime());
        int pain = care.getPain();
        telemetry.addData("BAYMAX", "pain %d/10 %s %s", pain, PainScale.bar(pain), PainScale.describe(pain));
        if (finished) {
            telemetry.addLine(satisfied ? Baymax.FIST_BUMP : Baymax.SATISFIED_QUESTION + " Press A.");
        }
        telemetry.addLine(checks.summary());
        for (String line : checks.lines()) {
            telemetry.addLine(line);
        }
        telemetry.update();
    }

    private void checkBattery() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 1) {
                lowest = Math.min(lowest, voltage);
            }
        }
        String text = String.format(Locale.US, "%.2f V", lowest);
        if (Double.isInfinite(lowest)) {
            checks.fail("Battery", "no reading");
        } else if (lowest >= 12.5) {
            checks.pass("Battery", text);
        } else if (lowest >= 12.0) {
            checks.warn("Battery", text + ": charge it before the next match");
        } else {
            checks.fail("Battery", text + ": change the battery");
        }
    }

    private void checkDrive(boolean spinWheels) {
        checks.set("Drive motors", Checklist.Status.RUN, "");
        StringBuilder detail = new StringBuilder();
        boolean missing = false;
        boolean dead = false;
        for (String name : DRIVE) {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
            if (motor == null) {
                missing = true;
                detail.append(name).append(" MISSING  ");
                continue;
            }
            if (!spinWheels) {
                continue;
            }
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            int before = motor.getCurrentPosition();
            motor.setPower(0.25);
            sleep(300);
            double current = motor.getCurrent(CurrentUnit.AMPS);
            sleep(150);
            motor.setPower(0);
            int moved = Math.abs(motor.getCurrentPosition() - before);
            boolean alive = current > 0.1 || moved > 20;
            dead |= !alive;
            detail.append(String.format(Locale.US, "%s %.1fA %dt%s  ", name, current, moved, alive ? "" : " DEAD"));
            sleep(150);
        }
        if (missing || dead) {
            checks.fail("Drive motors", detail.toString().trim());
        } else {
            checks.pass("Drive motors", spinWheels ? detail.toString().trim() : "all 4 configured (wheels not spun)");
        }
    }

    private void checkOdometry() {
        PinpointLocalizer localizer;
        try {
            localizer = new PinpointLocalizer(hardwareMap, BaygoConfig.PINPOINT);
        } catch (RuntimeException e) {
            checks.fail("Pinpoint", "not found: " + e.getMessage());
            checks.set("Odometry still", Checklist.Status.SKIP, "no Pinpoint");
            return;
        }
        ElapsedTime boot = new ElapsedTime();
        GoBildaPinpointDriver.DeviceStatus status = null;
        while (opModeIsActive() && boot.seconds() < 1.0) {
            localizer.update();
            status = localizer.getStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                break;
            }
        }
        if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
            checks.pass("Pinpoint", "READY");
        } else {
            checks.fail("Pinpoint", String.valueOf(status));
        }
        localizer.update();
        Pose start = localizer.getPose();
        ElapsedTime still = new ElapsedTime();
        while (opModeIsActive() && still.seconds() < 1.5) {
            localizer.update();
        }
        Pose end = localizer.getPose();
        double drift = end.distanceTo(start);
        double turn = Math.abs(Math.toDegrees(end.heading - start.heading));
        String text = String.format(Locale.US, "moved %.2f in, %.2f deg in 1.5 s, %d bad reads",
                drift, turn, localizer.getBadReadCount());
        if (drift < 0.3 && turn < 0.5) {
            checks.pass("Odometry still", text);
        } else if (drift < 1 && turn < 2) {
            checks.warn("Odometry still", text + " (was the robot moved?)");
        } else {
            checks.fail("Odometry still", text + ": check the pods");
        }
    }

    private void checkFlywheel() {
        Flywheel flywheel = new Flywheel(hardwareMap, BaygoConfig.FLYWHEEL);
        if (!flywheel.isAvailable()) {
            checks.warn("Flywheel", "not in the configuration");
            return;
        }
        checks.set("Flywheel", Checklist.Status.RUN, "spinning up to " + (int) TEST_RPM);
        show();
        ElapsedTime timer = new ElapsedTime();
        double reachedAt = Double.NaN;
        while (opModeIsActive() && timer.seconds() < 4) {
            flywheel.setTargetRpm(TEST_RPM);
            if (flywheel.isAtSpeed()) {
                reachedAt = timer.seconds();
                break;
            }
        }
        double rpm = flywheel.getRpm();
        flywheel.stop();
        ElapsedTime spinDown = new ElapsedTime();
        while (opModeIsActive() && spinDown.seconds() < 4 && flywheel.getRpm() > 300) {
            flywheel.update();
        }
        if (Double.isNaN(reachedAt)) {
            checks.fail("Flywheel", String.format(Locale.US, "only %.0f of %.0f rpm in 4 s", rpm, TEST_RPM));
        } else if (reachedAt <= 2.5) {
            checks.pass("Flywheel", String.format(Locale.US, "%.0f rpm in %.2f s", TEST_RPM, reachedAt));
        } else {
            checks.warn("Flywheel", String.format(Locale.US, "slow: %.2f s to %.0f rpm", reachedAt, TEST_RPM));
        }
    }

    private void checkTurret() {
        Turret turret = new Turret(hardwareMap, BaygoConfig.TURRET, false);
        if (!turret.isAvailable()) {
            checks.warn("Turret", "not in the configuration");
            return;
        }
        checks.set("Turret", Checklist.Status.RUN, "moving 15 deg");
        show();
        double home = turret.getAngle();
        double out = moveTurret(turret, home + Math.toRadians(15));
        double back = moveTurret(turret, home);
        turret.stop();
        if (Double.isNaN(out) || Double.isNaN(back)) {
            checks.fail("Turret", String.format(Locale.US, "did not reach the target (at %.1f deg)",
                    Math.toDegrees(turret.getAngle() - home)));
        } else {
            checks.pass("Turret", String.format(Locale.US, "15 deg in %.2f s, back in %.2f s", out, back));
        }
    }

    /** Seconds to reach the angle, or NaN after 1.5 s. */
    private double moveTurret(Turret turret, double angle) {
        ElapsedTime timer = new ElapsedTime();
        turret.aim(angle);
        while (opModeIsActive() && timer.seconds() < 1.5) {
            turret.update();
            if (turret.isOnTarget()) {
                return timer.seconds();
            }
        }
        return Double.NaN;
    }

    private void checkRoller(String check, String name, double stallCurrent) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            checks.warn(check, "not in the configuration");
            return;
        }
        checks.set(check, Checklist.Status.RUN, "");
        show();
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.5);
        sleep(400);
        double current = motor.getCurrent(CurrentUnit.AMPS);
        motor.setPower(0);
        String text = String.format(Locale.US, "%.2f A at half power", current);
        if (current < 0.05) {
            checks.fail(check, text + ": unplugged?");
        } else if (current >= stallCurrent) {
            checks.fail(check, text + ": stuck or rubbing");
        } else if (current >= stallCurrent * 0.6) {
            checks.warn(check, text + ": high, check for rubbing");
        } else {
            checks.pass(check, text);
        }
    }

    private void checkGate() {
        Servo gate = hardwareMap.tryGet(Servo.class, BaygoConfig.Names.GATE);
        if (gate == null) {
            checks.warn("Gate", "not in the configuration");
            return;
        }
        gate.setPosition(Shooter.gateClosed);
        checks.pass("Gate", "set closed (" + Shooter.gateClosed + "): look that it holds");
    }

    private void checkShotTable() {
        int points = BaygoConfig.SHOT.speedTable.size();
        if (points >= 3) {
            checks.pass("Shot table", points + " distances");
        } else {
            checks.warn("Shot table", points + " distances: fill it with BAYGO 6 - Shot Tuner");
        }
    }

    private void checkCamera() {
        RobotVision vision = new RobotVision(hardwareMap);
        if (!vision.isAvailable()) {
            checks.warn("Camera", "no camera: runs on odometry only");
            return;
        }
        checks.set("Camera", Checklist.Status.RUN, "starting");
        show();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 3) {
            sleep(100);
        }
        String status = vision.status();
        vision.close();
        if (status.startsWith("STREAMING")) {
            checks.pass("Camera", status);
        } else {
            checks.fail("Camera", status);
        }
    }

    private void checkDashboard() {
        if (BaygoDashboard.isRunning()) {
            checks.pass("Dashboard", "http://192.168.43.1:" + BaygoDashboard.getPort());
        } else {
            checks.warn("Dashboard", "not running (BaygoDashboardSetup.ENABLED?)");
        }
    }
}
