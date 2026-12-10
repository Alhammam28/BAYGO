package org.firstinspires.ftc.teamcode.baygo.biobuzz;

import com.baymax.baygo.actions.Action;
import com.baymax.baygo.actions.Actions;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.paths.Markers;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.season.biobuzz.AutoTiming;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Step;
import com.baymax.baygo.util.MatchTimer;

import org.firstinspires.ftc.teamcode.baygo.Shooter;

import java.util.ArrayList;
import java.util.List;

/**
 * BIOBUZZ auto steps as Actions on R2. BIOBUZZ Auto and the autos drawn in the Visualizer both use
 * it, and the dashboard simulates the same steps, so what you check there is what runs here.
 */
final class AutoSteps {
    private final BaygoRobot robot;
    private final Shooter shooter;
    private final MatchTimer timer;
    private final AutoTiming timing;
    private boolean spinning;

    AutoSteps(BaygoRobot robot, Shooter shooter, MatchTimer timer, AutoTiming timing) {
        this.robot = robot;
        this.shooter = shooter;
        this.timer = timer;
        this.timing = timing;
    }

    boolean isSpinning() {
        return spinning;
    }

    void setSpinning(boolean on) {
        spinning = on;
    }

    /** Path markers of the Visualizer: SPIN_UP, SPIN_DOWN, INTAKE_ON, INTAKE_OFF and HIVE_TIPPED. */
    Markers markers() {
        return new Markers()
                .on("SPIN_UP", () -> spinning = true)
                .on("SPIN_DOWN", () -> spinning = false)
                .on("INTAKE_ON", () -> shooter.intake(1))
                .on("INTAKE_OFF", () -> shooter.intake(0))
                .on("HIVE_TIPPED", robot::hiveTipped);
    }

    Action sequence(List<Step> steps) {
        List<Action> actions = new ArrayList<>();
        for (Step step : steps) {
            actions.add(toAction(step));
        }
        return Actions.sequence(actions.toArray(new Action[0]));
    }

    Action toAction(Step step) {
        Follower follower = robot.getFollower();
        switch (step.kind) {
            case SPIN_UP:
                return Actions.instant(() -> spinning = true);
            case SPIN_DOWN:
                return Actions.instant(() -> spinning = false);
            case INTAKE_ON:
                return Actions.instant(() -> shooter.intake(1));
            case INTAKE_OFF:
                return Actions.instant(() -> shooter.intake(0));
            case DRIVE:
                return Actions.follow(follower, step.path);
            case SHOOT:
                return shootVolley();
            case PICKUP:
                // Intake runs (INTAKE_ON before it); afterwards count R2 as full for the shot counter.
                return Actions.sequence(
                        Actions.waitSeconds(step.seconds),
                        Actions.instant(() -> shooter.getShotCounter().setLoaded(shooter.getShotCounter().capacity)));
            case WAIT_UNTIL:
                final double untilTime = step.seconds;
                return Actions.waitUntil(() -> timer.elapsed() >= untilTime);
            case WAIT:
                return Actions.waitSeconds(step.seconds);
            case HIVE_TIPPED:
            default:
                return Actions.instant(robot::hiveTipped);
        }
    }

    /**
     * Wait (at most readyTimeout) until the flywheel and turret are ready, feed for feedSeconds
     * (less when the shot counter saw every loaded ball go), then expect a TIP.
     */
    Action shootVolley() {
        return Actions.sequence(
                Actions.instant(() -> spinning = true),
                Actions.timeout(Actions.waitUntil(shooter::isReady), timing.readyTimeout),
                Actions.instant(() -> shooter.feed(true)),
                Actions.race(Actions.waitSeconds(timing.feedSeconds), Actions.waitUntil(shooter::isVolleyEmpty)),
                Actions.instant(() -> {
                    shooter.feed(false);
                    robot.hiveTipped();
                }));
    }
}
