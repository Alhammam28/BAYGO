package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.mechanisms.Flywheel;
import com.baymax.baygo.tuning.FlywheelFit;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.util.Locale;

/**
 * Auto-tune for the flywheel feedforward: runs the wheel at 8 powers from 0.3 to 1.0, waits for
 * each speed to settle and fits power = kS + kV * rpm (scaled to 12 V). The result goes to the
 * dashboard as suggestions for Flywheel kV and kS; then add kP on the Flywheel graph.
 * Take every ball out of the robot first.
 */
@TeleOp(name = "BAYGO 9 - Auto-Tune Flywheel", group = "BAYGO Tuning")
public class AutoTuneFlywheel extends LinearOpMode {
    private static final double[] POWERS = {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
    private static final double SETTLE_SECONDS = 1.5;
    private static final double MEASURE_SECONDS = 0.6;

    private MotorGroup motors;
    private VoltageSensor battery;
    private String lastStep = "-";

    @Override
    public void runOpMode() {
        Flywheel.Config config = BaygoConfig.FLYWHEEL;
        // Every flywheel motor with its own direction (BaygoConfig.FLYWHEEL.motors).
        motors = FtcMotors.group(hardwareMap, config.motors);
        battery = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;

        while (opModeInInit()) {
            telemetry.addLine("Auto-Tune Flywheel: take every ball out of the robot.");
            telemetry.addLine(!motors.isAvailable() ? "No flywheel motor in the configuration!" : "Press START, then A to begin (B stops).");
            telemetry.update();
        }
        FlywheelFit fit = null;
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed() && !!motors.isAvailable()) {
                fit = sweep(config);
                setPower(0);
                if (fit != null && fit.size() >= 3) {
                    BaygoDashboard.log("flywheel fit: " + fit.summary());
                    BaygoDashboard.suggest("Flywheel/kV", Double.parseDouble(String.format(Locale.US, "%.4e", fit.kV())),
                            "feedforward per rpm at 12 V");
                    BaygoDashboard.suggest("Flywheel/kS", Math.round(fit.kS() * 1000) / 1000.0, "power to start turning");
                }
            }
            telemetry.addLine("A: run the sweep (about 17 s).   B: stop.");
            telemetry.addData("last step", lastStep);
            telemetry.addData("result", fit == null || fit.size() < 3 ? "-" : fit.summary());
            telemetry.addLine("Suggestions appear on the dashboard (Live tab).");
            telemetry.update();
        }
        setPower(0);
    }

    private FlywheelFit sweep(Flywheel.Config config) {
        FlywheelFit fit = new FlywheelFit(config.nominalVoltage);
        for (double power : POWERS) {
            setPower(power);
            ElapsedTime timer = new ElapsedTime();
            double rpmSum = 0;
            double voltageSum = 0;
            int samples = 0;
            while (opModeIsActive() && timer.seconds() < SETTLE_SECONDS + MEASURE_SECONDS) {
                if (gamepad1.bWasPressed()) {
                    setPower(0);
                    lastStep = "stopped";
                    return null;
                }
                double rpm = motors.getVelocity() / config.ticksPerRevolution * 60.0 * config.gearRatio;
                BaygoDashboard.put("flywheel/rpm", rpm);
                BaygoDashboard.put("flywheel/power", power);
                if (timer.seconds() >= SETTLE_SECONDS) {
                    rpmSum += rpm;
                    voltageSum += battery == null ? config.nominalVoltage : battery.getVoltage();
                    samples++;
                }
                idle();
            }
            if (samples == 0) {
                return null;
            }
            double rpm = rpmSum / samples;
            double voltage = voltageSum / samples;
            fit.add(power, voltage, rpm);
            lastStep = String.format(Locale.US, "power %.1f: %.0f rpm at %.2f V", power, rpm, voltage);
            telemetry.addData("sweep", lastStep);
            telemetry.update();
        }
        return fit;
    }

    private void setPower(double power) {
        motors.setPower(power);
    }
}
