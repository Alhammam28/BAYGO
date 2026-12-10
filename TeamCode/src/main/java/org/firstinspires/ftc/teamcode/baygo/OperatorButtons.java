package org.firstinspires.ftc.teamcode.baygo;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.teleop.GamepadButton;

/**
 * gamepad2 (operator) buttons of the BIOBUZZ TeleOp. Change them here or live on the dashboard
 * (Tuning, group "Operator"). A clash with a driving or spot button shows on the Driver Station.
 */
public class OperatorButtons {
    @Tune(help = "gamepad2: flywheel on/off")
    public GamepadButton flywheel = GamepadButton.A;
    @Tune(help = "gamepad2: hold to shoot (feeds once everything is ready)")
    public GamepadButton shoot = GamepadButton.RIGHT_TRIGGER;
    @Tune(help = "gamepad2: auto-fire on/off (shoots by itself whenever a shot can score)")
    public GamepadButton autoFire = GamepadButton.Y;
    @Tune(help = "gamepad2: hold to run the intake")
    public GamepadButton intake = GamepadButton.LEFT_TRIGGER;
    @Tune(help = "gamepad2: hold to run the intake backwards")
    public GamepadButton reverseIntake = GamepadButton.LEFT_BUMPER;
    @Tune(help = "gamepad2: the HIVE tipped (aim at the other CELL)")
    public GamepadButton hiveTipped = GamepadButton.X;

    /** "A flywheel | RT shoot | Y auto-fire | LT intake | LB reverse | X HIVE tipped" */
    public String help() {
        return flywheel.label() + " flywheel | " + shoot.label() + " shoot | " + autoFire.label() + " auto-fire | "
                + intake.label() + " intake | " + reverseIntake.label() + " reverse | " + hiveTipped.label() + " HIVE tipped";
    }
}
