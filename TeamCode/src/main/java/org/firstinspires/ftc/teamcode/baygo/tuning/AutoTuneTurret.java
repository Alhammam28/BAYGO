package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.mechanisms.Turret;
import com.baymax.baygo.tuning.RelayTuner;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.util.Locale;

/**
 * Auto-tune for the turret position loop (relay method): the turret is pushed left and right with
 * a fixed power around where it stands; the swing it settles into gives the gains. The result
 * goes to the dashboard as suggestions for Turret pidf p and d. The turret only moves a few
 * degrees; it stops if it ever goes past maxSwing.
 */
@TeleOp(name = "BAYGO 10 - Auto-Tune Turret", group = "BAYGO Tuning")
public class AutoTuneTurret extends LinearOpMode {
    @Tune(min = 0.05, max = 0.6, step = 0.01, help = "Relay power: enough to move the turret, not much more")
    public static double relayPower = 0.2;
    @Tune(min = 0.1, max = 5, step = 0.1, degrees = true, help = "Switching band (a bit above the encoder noise)")
    public static double hysteresis = Math.toRadians(0.4);
    @Tune(min = 5, max = 90, step = 1, degrees = true, help = "Stop if the turret swings further than this")
    public static double maxSwing = Math.toRadians(30);

    private static final int CYCLES = 5;
    private static final double MAX_SECONDS = 15;

    private MotorGroup motor;
    private double ticksPerRadian;
    private double zeroTicks;

    @Override
    public void runOpMode() {
        Turret.Config config = BaygoConfig.TURRET;
        // The turret motor(s) with their directions (BaygoConfig.TURRET.motors); null when missing.
        MotorGroup group = FtcMotors.group(hardwareMap, config.motors);
        motor = group.isAvailable() ? group : null;
        ticksPerRadian = config.ticksPerTurretRevolution / (2 * Math.PI);
        BaygoDashboard.tuneStatics("TurretTune", "AutoTuneTurret", AutoTuneTurret.class);

        while (opModeInInit()) {
            telemetry.addLine("Auto-Tune Turret: keep hands and cables clear of the turret.");
            telemetry.addLine(motor == null ? "No turret motor in the configuration!" : "Press START, then A to begin (B stops).");
            telemetry.update();
        }
        String result = "-";
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed() && motor != null) {
                result = tune();
                motor.setPower(0);
                returnToZero();
            }
            telemetry.addLine("A: tune (about 5 to 15 s).   B: stop.");
            telemetry.addData("result", result);
            telemetry.addLine("Suggestions appear on the dashboard (Live tab).");
            telemetry.update();
        }
        if (motor != null) {
            motor.setPower(0);
        }
    }

    /** Angle from where the tune started, radians. */
    private double angle() {
        return (motor.getPosition() - zeroTicks) / ticksPerRadian;
    }

    private String tune() {
        zeroTicks = motor.getPosition();
        RelayTuner tuner = new RelayTuner(0, relayPower, hysteresis, CYCLES);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !tuner.isDone()) {
            if (gamepad1.bWasPressed()) {
                return "stopped";
            }
            double angle = angle();
            if (Math.abs(angle) > maxSwing) {
                return String.format(Locale.US, "swung %.0f deg: lower relayPower", Math.toDegrees(angle));
            }
            if (timer.seconds() > MAX_SECONDS) {
                return "no steady swing: raise relayPower";
            }
            motor.setPower(tuner.update(timer.seconds(), angle));
            BaygoDashboard.put("turret/angle", Math.toDegrees(angle));
            BaygoDashboard.put("turret/power", motor.getPower());
        }
        motor.setPower(0);
        double[] pid = tuner.pid();
        if (Double.isNaN(pid[0]) || pid[0] <= 0) {
            return "could not measure: " + tuner.summary();
        }
        BaygoDashboard.log("turret relay: " + tuner.summary());
        BaygoDashboard.suggest("Turret/pidf/p", Math.round(pid[0] * 1000) / 1000.0, "relay tune, power per radian");
        BaygoDashboard.suggest("Turret/pidf/i", 0, "the turret needs no I");
        BaygoDashboard.suggest("Turret/pidf/d", Math.round(pid[2] * 10000) / 10000.0, "relay tune");
        return tuner.summary();
    }

    /** Back to where the tune started with a gentle P loop. */
    private void returnToZero() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 1.5) {
            double power = Math.max(-0.3, Math.min(0.3, -1.5 * angle()));
            motor.setPower(Math.abs(angle()) < Math.toRadians(0.5) ? 0 : power);
        }
        motor.setPower(0);
    }
}
