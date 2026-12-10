package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.mechanisms.Calibratable;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.Turret;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.Shooter;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Zero and travel limits, set on the robot and saved there. Example, the turret: X frees it, turn
 * it by hand all the way right and press RB, all the way left and press LB, point it forward and
 * press A (zero; before or after the ends, the marked ends stay where they are). Y moves it between
 * the new limits to check. Everything is saved at once
 * (/sdcard/FIRST/baygo/tuning.properties) and the dashboard shows the same buttons (Live tab), so a
 * team mate can press them while you hold the mechanism.
 * <ul>
 *   <li>D-pad left / right: Turret, Slide (when its motors are configured), Gate servo.</li>
 *   <li>X: free (motors coast, move it by hand) / hold.</li>
 *   <li>Left stick: move it with the motor or the servo (inside the limits; the gate anywhere).</li>
 *   <li>RB: this end is the RIGHT end (turret, clockwise), the TOP (slide) or OPEN (gate).</li>
 *   <li>LB: this end is the LEFT end (turret), the BOTTOM (slide) or CLOSED (gate).</li>
 *   <li>A: zero here: the turret points forward / the slide is all the way down.</li>
 *   <li>Y: check the travel (goes to each end and back). B stops it.</li>
 *   <li>BACK: this one's limits back to the values in the code (re-calibrate from scratch).</li>
 * </ul>
 */
@TeleOp(name = "BAYGO 14 - Zero & Limits", group = "BAYGO Tuning")
public class ZeroAndLimits extends LinearOpMode {
    /** Something to calibrate: a Calibratable mechanism and its dashboard group. */
    private abstract static class Target {
        final String name;
        final String group;
        final String rightWord;
        final String leftWord;

        Target(String name, String group, String rightWord, String leftWord) {
            this.name = name;
            this.group = group;
            this.rightWord = rightWord;
            this.leftWord = leftWord;
        }

        abstract Calibratable mechanism();

        /** RB marks the upper limit (slide top, gate open) or the lower one (turret right = clockwise). */
        abstract boolean rightIsUpper();

        abstract void update();

        /** The travel check: goes to the place for this step (false when the check is done). */
        abstract boolean goTo(int step);

        abstract void stop();

        String[] ids() {
            String[] fields = mechanism().calibrationFields();
            String[] ids = new String[fields.length];
            for (int i = 0; i < fields.length; i++) {
                ids[i] = group + "/" + fields[i];
            }
            return ids;
        }
    }

    private final class TurretTarget extends Target {
        final Turret turret;

        TurretTarget(Turret turret) {
            super("Turret", "Turret", "right end", "left end");
            this.turret = turret;
        }

        Calibratable mechanism() {
            return turret;
        }

        boolean rightIsUpper() {
            return false;   // clockwise (right) is the negative angle
        }

        void update() {
            turret.update();
        }

        boolean goTo(int step) {
            double low = Math.toRadians(turret.lowerLimit() + 2);
            double high = Math.toRadians(turret.upperLimit() - 2);
            double[] targets = {low, high, 0};
            if (step >= targets.length) {
                return false;
            }
            turret.setFree(false);
            turret.aim(targets[step]);
            return true;
        }

        void stop() {
            turret.stop();
        }
    }

    private final class SlideTarget extends Target {
        final PositionMechanism slide;

        SlideTarget(PositionMechanism slide) {
            super("Slide", "Slide", "top", "bottom");
            this.slide = slide;
        }

        Calibratable mechanism() {
            return slide;
        }

        boolean rightIsUpper() {
            return true;
        }

        void update() {
            slide.update();
        }

        boolean goTo(int step) {
            double[] targets = {slide.lowerLimit(), slide.upperLimit(), slide.lowerLimit()};
            if (step >= targets.length) {
                return false;
            }
            slide.setFree(false);
            slide.setTarget(targets[step]);
            return true;
        }

        void stop() {
            slide.stop();
        }
    }

    /** The shooter's gate servo: two positions (open and closed) in Shooter.gateOpen / gateClosed. */
    private final class GateTarget extends Target implements Calibratable {
        final Servo gate;
        double position;
        boolean free;

        GateTarget(Servo gate) {
            super("Gate", "Shooter", "open", "closed");
            this.gate = gate;
            position = Shooter.gateClosed;
        }

        Calibratable mechanism() {
            return this;
        }

        boolean rightIsUpper() {
            return true;
        }

        void update() {
            if (!free) {
                gate.setPosition(position);
            }
        }

        boolean goTo(int step) {
            double[] targets = {Shooter.gateClosed, Shooter.gateOpen, Shooter.gateClosed};
            if (step >= targets.length) {
                return false;
            }
            free = false;
            position = targets[step];
            return true;
        }

        void stop() {
        }

        public String unit() {
            return "position";
        }

        public double position() {
            return position;
        }

        public double lowerLimit() {
            return Shooter.gateClosed;
        }

        public double upperLimit() {
            return Shooter.gateOpen;
        }

        public void setFree(boolean makeFree) {
            free = makeFree;   // a plain servo keeps its pulses; "free" only stops sending new positions
        }

        public boolean isFree() {
            return free;
        }

        public void zeroHere() {
        }

        public void forgetMarks() {
        }

        /** Open and closed are two named positions: not sorted. */
        public void setLimitHere(boolean upper) {
            if (upper) {
                Shooter.gateOpen = position;
            } else {
                Shooter.gateClosed = position;
            }
        }

        public void jog(double stick, double dt) {
            if (Math.abs(stick) >= 0.05) {
                free = false;
                position = Math.max(0, Math.min(1, position + stick * 0.3 * dt));
            }
        }

        public String[] calibrationFields() {
            return new String[] {"gateOpen", "gateClosed"};
        }
    }

    private final List<Target> targets = new ArrayList<>();
    private int selected;
    private int checkStep = -1;
    private double checkStepStart;
    private String message = "";

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, BaygoConfig.TURRET, false);
        if (turret.isAvailable()) {
            targets.add(new TurretTarget(turret));
        }
        PositionMechanism slide = new PositionMechanism(hardwareMap, BaygoConfig.SLIDE);
        if (slide.isAvailable()) {
            targets.add(new SlideTarget(slide));
        }
        Servo gate = hardwareMap.tryGet(Servo.class, BaygoConfig.Names.GATE);
        if (gate != null) {
            targets.add(new GateTarget(gate));
        }
        for (Target target : targets) {
            String n = target.name;
            BaygoDashboard.action(n, n + ": free / hold", "Motors coast so you can move it by hand (press again to hold)");
            BaygoDashboard.action(n, n + ": " + target.rightWord + " here", "This is the " + target.rightWord + " (saved)");
            BaygoDashboard.action(n, n + ": " + target.leftWord + " here", "This is the " + target.leftWord + " (saved)");
            if (!(target instanceof GateTarget)) {
                BaygoDashboard.action(n, n + ": zero here", "It is at its start position now (turret forward, slide down)");
            }
            BaygoDashboard.action(n, n + ": check travel", "Goes to each end and back");
            BaygoDashboard.action(n, n + ": code values", "Back to the limits written in the code (saved)");
        }

        while (opModeInInit()) {
            telemetry.addLine("BAYGO 14 - Zero & Limits");
            telemetry.addLine(targets.isEmpty() ? "Nothing to calibrate: no turret, slide or gate in the configuration."
                    : "Found: " + names() + ". Press START.");
            telemetry.addLine("Keep fingers clear: the motors move when you press Y or use the stick.");
            telemetry.update();
        }
        if (targets.isEmpty()) {
            return;
        }
        double last = getRuntime();
        while (opModeIsActive()) {
            double now = getRuntime();
            double dt = Math.min(0.1, now - last);
            last = now;
            Target target = targets.get(selected);
            Calibratable mechanism = target.mechanism();

            // The SDK's ...WasPressed() is true once per press: read each one once.
            boolean next = gamepad1.dpadRightWasPressed();
            boolean previous = gamepad1.dpadLeftWasPressed();
            if (next || previous) {
                checkStep = -1;
                target.stop();
                selected = (selected + (next ? 1 : targets.size() - 1)) % targets.size();
                continue;
            }
            String pressed = BaygoDashboard.takeAction();
            if (gamepad1.xWasPressed() || is(pressed, target, "free / hold")) {
                mechanism.setFree(!mechanism.isFree());
                message = mechanism.isFree() ? "FREE: move it by hand" : "holding";
            }
            if (gamepad1.rightBumperWasPressed() || is(pressed, target, target.rightWord + " here")) {
                mechanism.setLimitHere(target.rightIsUpper());
                save(target, target.rightWord + " = " + format(mechanism.position(), mechanism.unit()));
            }
            if (gamepad1.leftBumperWasPressed() || is(pressed, target, target.leftWord + " here")) {
                mechanism.setLimitHere(!target.rightIsUpper());
                save(target, target.leftWord + " = " + format(mechanism.position(), mechanism.unit()));
            }
            if ((gamepad1.aWasPressed() || is(pressed, target, "zero here")) && !(target instanceof GateTarget)) {
                mechanism.zeroHere();
                message = "zero set here: " + format(mechanism.position(), mechanism.unit());
            }
            if (gamepad1.backWasPressed() || is(pressed, target, "code values")) {
                for (String id : target.ids()) {
                    BaygoDashboard.tuning().reset(id);
                }
                mechanism.forgetMarks();
                save(target, "back to the code values");
            }
            if (gamepad1.yWasPressed() || is(pressed, target, "check travel")) {
                checkStep = 0;
                checkStepStart = now;
                target.goTo(0);
                message = "checking the travel (B stops)";
            }
            if (gamepad1.bWasPressed()) {
                checkStep = -1;
                target.stop();
                message = "stopped";
            }
            if (checkStep >= 0 && now - checkStepStart > 2.5) {
                checkStep++;
                checkStepStart = now;
                if (!target.goTo(checkStep)) {
                    checkStep = -1;
                    message = "travel checked";
                }
            }
            double stick = target instanceof SlideTarget ? -gamepad1.left_stick_y : -gamepad1.left_stick_x;
            if (checkStep < 0) {
                mechanism.jog(stick, dt);
            }
            target.update();

            telemetry.addData("Calibrating", "%s   (D-pad: %s)", target.name, names());
            telemetry.addData("Position", "%s%s", format(mechanism.position(), mechanism.unit()),
                    mechanism.isFree() ? "   FREE (move it by hand)" : "");
            telemetry.addData("Limits", "%s to %s", format(mechanism.lowerLimit(), mechanism.unit()),
                    format(mechanism.upperLimit(), mechanism.unit()));
            telemetry.addLine("X free/hold | stick move | RB " + target.rightWord + " | LB " + target.leftWord
                    + (target instanceof GateTarget ? "" : " | A zero") + " | Y check | BACK code values");
            if (!message.isEmpty()) {
                telemetry.addData("Last", message);
            }
            telemetry.update();
            BaygoDashboard.put("calibrate/" + target.name + "/position", mechanism.position());
            BaygoDashboard.put("calibrate/" + target.name + "/lower", mechanism.lowerLimit());
            BaygoDashboard.put("calibrate/" + target.name + "/upper", mechanism.upperLimit());
            BaygoDashboard.put("calibrate/" + target.name + "/free", mechanism.isFree());
        }
        for (Target target : targets) {
            target.stop();
            if (target.mechanism().isFree()) {
                target.mechanism().setFree(false);
            }
        }
    }

    private boolean is(String pressed, Target target, String what) {
        return pressed != null && pressed.equals(target.name + ": " + what);
    }

    /** Saves the marked values on the robot at once (and tells the dashboard). */
    private void save(Target target, String what) {
        try {
            if (BaygoDashboard.tuning().getStorage() != null) {
                BaygoDashboard.tuning().saveIds(target.ids());
                message = target.name + " " + what + " (saved)";
            } else {
                BaygoDashboard.tuning().touch();
                message = target.name + " " + what + " (not saved: no dashboard storage)";
            }
        } catch (java.io.IOException e) {
            message = target.name + " " + what + " (could not save: " + e.getMessage() + ")";
        }
        BaygoDashboard.log(message);
    }

    private String names() {
        StringBuilder list = new StringBuilder();
        for (Target target : targets) {
            list.append(list.length() == 0 ? "" : ", ").append(target.name);
        }
        return list.toString();
    }

    private static String format(double value, String unit) {
        return "position".equals(unit) ? String.format(Locale.US, "%.3f", value) : String.format(Locale.US, "%.1f %s", value, unit);
    }
}
