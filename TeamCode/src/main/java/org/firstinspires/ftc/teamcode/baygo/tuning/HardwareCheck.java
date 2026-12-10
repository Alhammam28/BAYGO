package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.hardware.MotorGroup;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.BaygoConfig.Names;
import org.firstinspires.ftc.teamcode.baygo.Shooter;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Step 0: is everything plugged in and named right? Lists every device of the BAYMAX R2
 * configuration as OK or MISSING, then lets you test them one at a time.
 * D-pad up/down: pick a device. Motors: left stick up/down runs it (RB = full power, otherwise 40%).
 * Gate servo: left stick moves it, A = gate open, B = gate closed (positions from Shooter).
 * Wheels off the ground for the drive motors!
 */
@TeleOp(name = "BAYGO 0 - Hardware Check", group = "BAYGO Tuning")
public class HardwareCheck extends OpMode {
    /** R2's motors and their ports (from the CAD wiring). */
    private static final String[][] R2_PORTS = {
            {Names.FRONT_LEFT, "Control Hub motor 0"}, {Names.BACK_LEFT, "Control Hub motor 1"},
            {Names.FRONT_RIGHT, "Control Hub motor 2"}, {Names.BACK_RIGHT, "Control Hub motor 3"},
            {Names.FLYWHEEL, "Expansion Hub motor 0"}, {Names.TURRET, "Expansion Hub motor 1"},
            {Names.KICKER, "Expansion Hub motor 2"}, {Names.INTAKE, "Expansion Hub motor 3"}
    };

    /** Every motor of BaygoConfig: the drive, and each mechanism's motors (extra ones added there too). */
    private String[] MOTOR_NAMES;
    private String[] MOTOR_PORTS;
    private DcMotorEx[] motors;
    private Servo gate;
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor battery;
    private int selected;
    private double gatePosition = Shooter.gateClosed;

    private static List<String> allMotorNames() {
        List<String> names = new ArrayList<>(Arrays.asList(
                BaygoConfig.DRIVE.frontLeftName, BaygoConfig.DRIVE.backLeftName,
                BaygoConfig.DRIVE.frontRightName, BaygoConfig.DRIVE.backRightName));
        MotorGroup.Config[] groups = {
                BaygoConfig.FLYWHEEL.motors, BaygoConfig.TURRET.motors, BaygoConfig.KICKER.motors,
                BaygoConfig.INTAKE.motors, BaygoConfig.SLIDE.motors};
        for (MotorGroup.Config group : groups) {
            for (String name : group.names()) {
                if (!names.contains(name)) {
                    names.add(name);
                }
            }
        }
        return names;
    }

    private static String portOf(String name) {
        for (String[] entry : R2_PORTS) {
            if (entry[0].equals(name)) {
                return entry[1];
            }
        }
        return "(BaygoConfig)";
    }

    @Override
    public void init() {
        List<String> names = allMotorNames();
        MOTOR_NAMES = names.toArray(new String[0]);
        MOTOR_PORTS = new String[MOTOR_NAMES.length];
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            MOTOR_PORTS[i] = portOf(MOTOR_NAMES[i]);
        }
        motors = new DcMotorEx[MOTOR_NAMES.length];
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAMES[i]);
            if (motors[i] != null) {
                motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
        }
        gate = hardwareMap.tryGet(Servo.class, Names.GATE);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, Names.PINPOINT);
        if (pinpoint != null) {
            pinpoint.resetPosAndIMU();
        }
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
    }

    @Override
    public void init_loop() {
        telemetry.addLine("BAYMAX R2 configuration check (press START to test devices)");
        addDeviceList();
    }

    @Override
    public void loop() {
        int devices = MOTOR_NAMES.length + 1;
        if (gamepad1.dpadDownWasPressed()) {
            selected = (selected + 1) % devices;
        }
        if (gamepad1.dpadUpWasPressed()) {
            selected = (selected + devices - 1) % devices;
        }

        double stick = -gamepad1.left_stick_y;
        double power = Math.abs(stick) < 0.05 ? 0 : stick * (gamepad1.right_bumper ? 1.0 : 0.4);
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] != null) {
                motors[i].setPower(i == selected ? power : 0);
            }
        }
        if (selected == MOTOR_NAMES.length && gate != null) {
            if (gamepad1.aWasPressed()) {
                gatePosition = Shooter.gateOpen;
            }
            if (gamepad1.bWasPressed()) {
                gatePosition = Shooter.gateClosed;
            }
            gatePosition = Math.max(0, Math.min(1, gatePosition + gamepad1.left_stick_x * 0.005));
            gate.setPosition(gatePosition);
        }
        if (pinpoint != null) {
            pinpoint.update();
        }

        telemetry.addLine("D-pad: pick | left stick: run (RB = full power) | gate: A open, B closed");
        addDeviceList();
        if (pinpoint != null) {
            telemetry.addData("Pinpoint", "%s | x %.1f in  y %.1f in  heading %.1f deg | pods X %d  Y %d",
                    pinpoint.getDeviceStatus(), pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.DEGREES), pinpoint.getEncoderX(), pinpoint.getEncoderY());
            telemetry.addLine("Push the robot forward: x and pod X must grow. Push it left: y and pod Y must grow.");
        }
        showOnDashboard(power);
    }

    @Override
    public void stop() {
        if (motors == null) {
            return;
        }
        for (DcMotorEx motor : motors) {
            if (motor != null) {
                motor.setPower(0);
            }
        }
    }

    private void addDeviceList() {
        int missing = 0;
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            DcMotorEx motor = motors[i];
            if (motor == null) {
                missing++;
            }
            telemetry.addLine(String.format(Locale.US, "%s %-10s %-22s %s",
                    i == selected ? ">>" : "  ", MOTOR_NAMES[i], MOTOR_PORTS[i],
                    motor == null ? "MISSING" : String.format(Locale.US, "OK  ticks %d  %.0f t/s  %.2f A",
                            motor.getCurrentPosition(), motor.getVelocity(),
                            motor.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS))));
        }
        if (gate == null) {
            missing++;
        }
        telemetry.addLine(String.format(Locale.US, "%s %-10s %-22s %s", selected == MOTOR_NAMES.length ? ">>" : "  ",
                Names.GATE, "Control Hub servo 0", gate == null ? "MISSING" : String.format(Locale.US, "OK  position %.3f", gatePosition)));
        if (pinpoint == null) {
            missing++;
        }
        telemetry.addLine(String.format(Locale.US, "   %-10s %-22s %s", Names.PINPOINT, "Control Hub I2C bus 1",
                pinpoint == null ? "MISSING" : "OK"));
        if (battery != null) {
            telemetry.addData("Battery", "%.2f V", battery.getVoltage());
        }
        telemetry.addLine(missing == 0 ? "All devices found." : missing + " device(s) MISSING: check the active configuration and the wiring.");
    }

    private void showOnDashboard(double power) {
        if (!BaygoDashboard.isRunning()) {
            return;
        }
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            if (motors[i] != null) {
                BaygoDashboard.put("check/" + MOTOR_NAMES[i] + " ticks", motors[i].getCurrentPosition());
                BaygoDashboard.put("check/" + MOTOR_NAMES[i] + " velocity", motors[i].getVelocity());
            } else {
                BaygoDashboard.put("check/" + MOTOR_NAMES[i], "MISSING");
            }
        }
        BaygoDashboard.put("check/selected", selected < MOTOR_NAMES.length ? MOTOR_NAMES[selected] : Names.GATE);
        BaygoDashboard.put("check/power", power);
        BaygoDashboard.put("check/gate", gate == null ? "MISSING" : String.format(Locale.US, "%.3f", gatePosition));
        if (pinpoint != null) {
            BaygoDashboard.put("check/pinpoint", String.valueOf(pinpoint.getDeviceStatus()));
            BaygoDashboard.put("check/pinpoint pod X", pinpoint.getEncoderX());
            BaygoDashboard.put("check/pinpoint pod Y", pinpoint.getEncoderY());
        }
    }
}
