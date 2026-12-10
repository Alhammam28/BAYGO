package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.hardware.FtcMotors;
import com.baymax.baygo.hardware.MotorGroup;
import com.baymax.baygo.hardware.VoltageSource;
import com.baymax.baygo.mechanisms.Flywheel;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.Turret;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.baymax.baygo.tuning.DirectionCheck;
import com.baymax.baygo.tuning.GravityFinder;
import com.baymax.baygo.tuning.PositionAutoTuner;
import com.baymax.baygo.tuning.VelocitySweep;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One place to tune the PIDF of every mechanism: Slide, Turret, Flywheel, Intake, Kicker (any
 * number of motors each). Pick one with the D-pad, give it step targets and watch target against
 * measured on the dashboard graph ("tune/..."), change the gains live on the dashboard (Tuning
 * tab, the mechanism's group), and let it find what it can by itself:
 * <ul>
 * <li>X: direction check, each motor alone; Y flips the ones that turn the wrong way (saved).</li>
 * <li>RB: auto-tune. Slide: kG (and kS) from a slow power ramp, then P and D from a relay test.
 * Intake / Kicker: kV and kS from a power sweep. The results appear as dashboard suggestions.</li>
 * </ul>
 */
@TeleOp(name = "BAYGO 13 - Mechanism Tuner", group = "BAYGO Tuning")
public class MechanismTuner extends LinearOpMode {
    /** One mechanism as the tuner sees it. */
    private abstract static class Item {
        final String name;

        Item(String name) {
            this.name = name;
        }

        abstract MotorGroup motors();

        boolean available() {
            return motors().isAvailable();
        }

        /** A: step between two targets (or off / on). */
        abstract void step(boolean high);

        /** D-pad up/down: move the step target. */
        abstract void nudge(int direction);

        /** Left stick. */
        void manual(double stick) {
        }

        abstract void update();

        abstract void stop();

        abstract String status();

        abstract double target();

        abstract double measured();

        abstract double power();

        /** What to change on the dashboard. */
        abstract String help();
    }

    private final class PositionItem extends Item {
        final PositionMechanism mechanism;
        double highFraction = 0.7;

        PositionItem(String name, PositionMechanism mechanism) {
            super(name);
            this.mechanism = mechanism;
        }

        MotorGroup motors() {
            return mechanism.getMotors();
        }

        double positionAt(double fraction) {
            PositionMechanism.Config config = mechanism.getConfig();
            return config.min + fraction * (config.max - config.min);
        }

        void step(boolean high) {
            mechanism.setTarget(positionAt(high ? highFraction : 0.2));
        }

        void nudge(int direction) {
            highFraction = Math.max(0.3, Math.min(1.0, highFraction + 0.1 * direction));
            mechanism.setTarget(positionAt(highFraction));
        }

        void manual(double stick) {
            mechanism.manual(stick);
        }

        void update() {
            mechanism.update();
        }

        void stop() {
            mechanism.stop();
        }

        String status() {
            return mechanism.status() + (mechanism.getMessage().isEmpty() ? "" : " | " + mechanism.getMessage());
        }

        double target() {
            return mechanism.getTarget();
        }

        double measured() {
            return mechanism.getPosition();
        }

        double power() {
            return mechanism.getPower();
        }

        String help() {
            return name + ": pidf p (stiffness), d (damping), kG (holds it up), kV + maxVelocity / maxAcceleration (smooth moves)";
        }
    }

    private final class VelocityItem extends Item {
        final VelocityMechanism mechanism;
        double fraction = 1;
        boolean on;

        VelocityItem(String name, VelocityMechanism mechanism) {
            super(name);
            this.mechanism = mechanism;
        }

        MotorGroup motors() {
            return mechanism.getMotors();
        }

        void step(boolean high) {
            on = high;
            mechanism.run(on ? fraction : 0);
        }

        void nudge(int direction) {
            fraction = Math.max(0.1, Math.min(1, fraction + 0.1 * direction));
            if (on) {
                mechanism.run(fraction);
            }
        }

        void update() {
            mechanism.update();
        }

        void stop() {
            on = false;
            mechanism.stop();
        }

        String status() {
            return mechanism.status() + String.format(Locale.US, " | run(%.1f)", fraction)
                    + (mechanism.getWarning().isEmpty() ? "" : " | " + mechanism.getWarning());
        }

        double target() {
            return mechanism.getTargetRpm();
        }

        double measured() {
            return mechanism.getRpm();
        }

        double power() {
            return mechanism.getPower();
        }

        String help() {
            return name + ": control POWER or VELOCITY, runRpm, kV (feedforward), kP, kS";
        }
    }

    private final class FlywheelItem extends Item {
        final Flywheel flywheel;
        double rpm = 3000;
        boolean on;

        FlywheelItem(Flywheel flywheel) {
            super("Flywheel");
            this.flywheel = flywheel;
        }

        MotorGroup motors() {
            return flywheel.getMotors();
        }

        void step(boolean high) {
            on = high;
        }

        void nudge(int direction) {
            rpm = Math.max(500, Math.min(6000, rpm + 250 * direction));
        }

        void update() {
            flywheel.setTargetRpm(on ? rpm : 0);
        }

        void stop() {
            on = false;
            flywheel.stop();
        }

        String status() {
            return String.format(Locale.US, "%.0f / %.0f rpm (power %.2f)%s", flywheel.getRpm(), flywheel.getTargetRpm(),
                    flywheel.getPower(), flywheel.isAtSpeed() ? " AT SPEED" : "");
        }

        double target() {
            return flywheel.getTargetRpm();
        }

        double measured() {
            return flywheel.getRpm();
        }

        double power() {
            return flywheel.getPower();
        }

        String help() {
            return "Flywheel: kV (BAYGO 9 measures it), then kP; kI only for a steady error";
        }
    }

    private final class TurretItem extends Item {
        final Turret turret;
        double highDegrees = 45;

        TurretItem(Turret turret) {
            super("Turret");
            this.turret = turret;
        }

        MotorGroup motors() {
            return turret.getMotors();
        }

        void step(boolean high) {
            turret.aim(Math.toRadians(high ? highDegrees : 0));
        }

        void nudge(int direction) {
            highDegrees = Math.max(10, Math.min(170, highDegrees + 10 * direction));
            turret.aim(Math.toRadians(highDegrees));
        }

        void update() {
            turret.update();
        }

        void stop() {
            turret.stop();
        }

        String status() {
            return String.format(Locale.US, "%.1f -> %.1f deg (power %.2f)", Math.toDegrees(turret.getAngle()),
                    Math.toDegrees(turret.getTargetAngle()), turret.getPower());
        }

        double target() {
            return Math.toDegrees(turret.getTargetAngle());
        }

        double measured() {
            return Math.toDegrees(turret.getAngle());
        }

        double power() {
            return turret.getPower();
        }

        String help() {
            return "Turret: pidf p and d (BAYGO 10 measures them), maxPower";
        }
    }

    private final List<Item> items = new ArrayList<>();
    private int selected;
    private boolean high;
    private DirectionCheck check;
    /** The last finished direction check (Y applies its fix) and what it showed. */
    private DirectionCheck finishedCheck;
    private List<String> lastCheckLines;
    private GravityFinder gravity;
    private PositionAutoTuner relay;
    private VelocitySweep sweep;
    private String result = "";

    @Override
    public void runOpMode() {
        VoltageSource battery = FtcMotors.battery(hardwareMap);
        items.add(new PositionItem("Slide", new PositionMechanism(hardwareMap, BaygoConfig.SLIDE)));
        items.add(new TurretItem(new Turret(hardwareMap, BaygoConfig.TURRET, false)));
        items.add(new FlywheelItem(new Flywheel(hardwareMap, BaygoConfig.FLYWHEEL)));
        items.add(new VelocityItem("Intake", new VelocityMechanism(hardwareMap, BaygoConfig.INTAKE)));
        items.add(new VelocityItem("Kicker", new VelocityMechanism(hardwareMap, BaygoConfig.KICKER)));
        selected = firstAvailable();

        while (opModeInInit()) {
            telemetry.addLine("Mechanism Tuner: keep hands clear. Press START.");
            for (Item item : items) {
                telemetry.addData(item.name, item.available() ? "found (" + item.motors().size() + " motor(s))"
                        : item.motors().getConfig().count() == 0 ? "not set up (BaygoConfig)" : "MISSING " + item.motors().getMissing());
            }
            telemetry.update();
        }

        while (opModeIsActive()) {
            Item item = items.get(selected);
            boolean testing = check != null || gravity != null || relay != null || sweep != null;
            if (gamepad1.bWasPressed()) {
                cancelTests();
                item.stop();
                result = "stopped";
            } else if (testing) {
                runTests(item, battery);
            } else {
                boolean right = gamepad1.dpadRightWasPressed();
                boolean left = gamepad1.dpadLeftWasPressed();
                if (right || left) {
                    item.stop();
                    selected = next(right ? 1 : -1);
                    item = items.get(selected);
                    result = "";
                    high = false;
                }
                if (gamepad1.aWasPressed()) {
                    high = !high;
                    item.step(high);
                }
                if (gamepad1.dpadUpWasPressed()) {
                    item.nudge(1);
                }
                if (gamepad1.dpadDownWasPressed()) {
                    item.nudge(-1);
                }
                item.manual(-gamepad1.left_stick_y);
                if (gamepad1.xWasPressed() && item.available()) {
                    item.stop();
                    check = new DirectionCheck(item.motors());
                    check.start(getRuntime());
                    result = "direction check...";
                }
                if (gamepad1.yWasPressed()) {
                    result = fixDirections(item);
                }
                if (gamepad1.rightBumperWasPressed() && item.available()) {
                    startAutoTune(item, battery);
                }
                if (gamepad1.leftBumperWasPressed() && item instanceof PositionItem) {
                    ((PositionItem) item).mechanism.home();
                }
                item.update();
            }

            telemetry.addLine("BAYGO 13 - Mechanism Tuner   (D-pad left/right: pick)");
            telemetry.addData("Mechanism", "< %s >  %s", item.name, item.available() ? "" : "NOT FOUND");
            telemetry.addData("Now", item.available() ? item.status() : "missing: " + item.motors().getMissing());
            telemetry.addLine("A: step   D-pad up/down: change the step   left stick: by hand");
            telemetry.addLine("X: direction check   Y: fix reversed motors   RB: auto-tune   LB: home   B: stop");
            telemetry.addLine("Dashboard: " + item.help());
            if (check != null || lastCheckLines != null) {
                for (String line : check != null ? check.lines() : lastCheckLines) {
                    telemetry.addLine(line);
                }
            }
            if (!result.isEmpty()) {
                telemetry.addData("Result", result);
            }
            showOnDashboard(item);
            telemetry.update();
        }
        for (Item item : items) {
            item.stop();
        }
    }

    private void runTests(Item item, VoltageSource battery) {
        double now = getRuntime();
        if (check != null && check.update(now)) {
            lastCheckLines = check.lines();
            finishedCheck = check;
            result = check.reversedMotors().isEmpty() ? "every motor turns the same way"
                    : "reversed: motor " + check.reversedMotors() + " (Y fixes it)";
            check = null;
        }
        if (gravity != null && gravity.update(now)) {
            result = gravity.getMessage();
            if (gravity.getPhase() == GravityFinder.Phase.DONE && !Double.isNaN(gravity.kG())) {
                BaygoDashboard.suggest(item.name + "/kG", round(gravity.kG(), 3), "power that holds it up");
                BaygoDashboard.suggest(item.name + "/kS", round(gravity.kS(), 3), "power that overcomes friction");
                PositionMechanism mechanism = ((PositionItem) item).mechanism;
                mechanism.getConfig().kG = gravity.kG();   // the relay test needs it now; Apply keeps it
                relay = new PositionAutoTuner(mechanism);
                relay.start(now);
            }
            gravity = null;
        }
        if (relay != null && relay.update(now)) {
            result = relay.getMessage();
            if (relay.getPhase() == PositionAutoTuner.Phase.DONE) {
                double[] pid = relay.gains();
                BaygoDashboard.suggest(item.name + "/pidf/p", round(pid[0], 4), "relay test");
                BaygoDashboard.suggest(item.name + "/pidf/d", round(pid[2], 5), "relay test");
            }
            relay = null;
        }
        if (sweep != null && sweep.update(now)) {
            result = sweep.getMessage();
            if (sweep.isValid()) {
                BaygoDashboard.suggest(item.name + "/kV", Double.parseDouble(String.format(Locale.US, "%.4e", sweep.kV())),
                        "power per RPM at 12 V");
                BaygoDashboard.suggest(item.name + "/kS", round(sweep.kS(), 3), "power that starts it turning");
            }
            sweep = null;
        }
    }

    private void startAutoTune(Item item, VoltageSource battery) {
        double now = getRuntime();
        item.stop();
        if (item instanceof PositionItem) {
            PositionMechanism mechanism = ((PositionItem) item).mechanism;
            if (mechanism.getConfig().gravity == PositionMechanism.Gravity.NONE) {
                relay = new PositionAutoTuner(mechanism);
                relay.start(now);
                result = "relay test...";
            } else {
                gravity = new GravityFinder(mechanism);
                gravity.start(now);
                result = "measuring kG...";
            }
        } else if (item instanceof VelocityItem) {
            sweep = new VelocitySweep(((VelocityItem) item).mechanism, battery);
            sweep.start(now);
            result = "power sweep (about 14 s)...";
        } else if (item instanceof FlywheelItem) {
            result = "use BAYGO 9 - Auto-Tune Flywheel";
        } else {
            result = "use BAYGO 10 - Auto-Tune Turret";
        }
    }

    private String fixDirections(Item item) {
        if (finishedCheck == null || finishedCheck.reversedMotors().isEmpty()) {
            return "run the direction check (X) first";
        }
        List<String> changes = finishedCheck.fix();
        BaygoDashboard.tuning().touch();
        String saved = "";
        if (BaygoDashboard.tuning().getStorage() != null) {
            try {
                BaygoDashboard.tuning().saveGroup(item.name + "/motors/");
                saved = " (saved on the robot)";
            } catch (java.io.IOException e) {
                saved = " (could not save: " + e.getMessage() + ")";
            }
        }
        BaygoDashboard.log(item.name + " directions fixed: " + changes);
        lastCheckLines = finishedCheck.lines();
        finishedCheck = null;
        return "flipped " + changes + saved + ". Copy Java puts it in BaygoConfig.";
    }

    private void cancelTests() {
        if (check != null) {
            check.cancel();
        }
        if (relay != null) {
            relay.cancel();
        }
        if (sweep != null) {
            sweep.cancel();
        }
        check = null;
        gravity = null;
        relay = null;
        sweep = null;
    }

    private void showOnDashboard(Item item) {
        if (!BaygoDashboard.isRunning()) {
            return;
        }
        BaygoDashboard.put("tune/mechanism", item.name);
        BaygoDashboard.put("tune/target", item.target());
        BaygoDashboard.put("tune/measured", item.measured());
        BaygoDashboard.put("tune/error", item.target() - item.measured());
        BaygoDashboard.put("tune/power", item.power());
    }

    private int firstAvailable() {
        for (int i = 0; i < items.size(); i++) {
            if (items.get(i).available()) {
                return i;
            }
        }
        return 0;
    }

    private int next(int direction) {
        int index = selected;
        for (int tries = 0; tries < items.size(); tries++) {
            index = (index + direction + items.size()) % items.size();
            if (items.get(index).available()) {
                return index;
            }
        }
        return (selected + direction + items.size()) % items.size();
    }

    private static double round(double value, int digits) {
        double scale = Math.pow(10, digits);
        return Math.round(value * scale) / scale;
    }
}
