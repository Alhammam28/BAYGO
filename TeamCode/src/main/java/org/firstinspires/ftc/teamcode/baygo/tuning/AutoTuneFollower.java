package org.firstinspires.ftc.teamcode.baygo.tuning;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.tuning.FollowerAutoTuner;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;

import java.io.IOException;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Auto-tune for the whole follower, hands off: F (friction), then heading P and D, translational
 * P and D, drive P and D, and the spot lock gains, one after the other. Each stage keeps trying
 * gains a bit higher and lower and keeps only what makes the moves clearly better, until it stops
 * improving; then the next stage starts with the best gains in place. The new values are live at
 * once (the Tuning panel shows them); Y saves them on the robot like Save on the dashboard.
 * <p>
 * Run "BAYGO 8 - Auto-Tune Drive" first (top speed and braking). The robot needs about 4 ft of
 * clear floor in front of it and 1 ft on each side and behind; it always comes back to where it
 * started. A starts, B stops at any time (the best values found so far stay). About 4 to 8 minutes.
 * What to tune and how big the moves are: "Auto-Tune" group on the dashboard.
 */
@TeleOp(name = "BAYGO 15 - Auto-Tune Follower", group = "BAYGO Tuning")
public class AutoTuneFollower extends LinearOpMode {
    /** Which stages run and how big the test moves are (dashboard group "Auto-Tune"). */
    public static final FollowerAutoTuner.Settings SETTINGS = new FollowerAutoTuner.Settings();
    private static final String CARD = "Auto-Tune Follower";

    private Follower follower;
    private FollowerAutoTuner tuner;
    private boolean reported;
    private String saved = "";

    @Override
    public void runOpMode() {
        follower = BaygoConfig.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72, 72, Math.PI / 2));
        BaygoDashboard.tune("Auto-Tune", "AutoTuneFollower.SETTINGS", SETTINGS);
        BaygoDashboard.clearChecklist();

        while (opModeInInit()) {
            telemetry.addLine("Auto-Tune Follower: F, heading, translational, drive and lock, one after the other.");
            telemetry.addLine("Run BAYGO 8 (Auto-Tune Drive) first.");
            telemetry.addLine("Clear floor: about 4 ft in front, 1 ft on each side and behind.");
            telemetry.addLine("START, then A to begin. B stops at any time (the best values so far stay).");
            telemetry.update();
        }
        ElapsedTime clock = new ElapsedTime();
        while (opModeIsActive()) {
            double now = clock.seconds();
            boolean running = tuner != null && tuner.isRunning();
            if (running) {
                if (gamepad1.bWasPressed()) {
                    tuner.cancel();
                } else {
                    tuner.update(now);
                }
            } else {
                if (gamepad1.aWasPressed()) {
                    begin(now);
                } else if (gamepad1.yWasPressed() && tuner != null && !tuner.getChanges().isEmpty()) {
                    save();
                }
                follower.update();
            }
            if (tuner != null && !tuner.isRunning() && !reported) {
                report();
            }
            show();
        }
        if (tuner != null && tuner.isRunning()) {
            tuner.cancel();
        }
        follower.breakFollowing();
    }

    private void begin(double now) {
        tuner = new FollowerAutoTuner(follower, SETTINGS);
        reported = false;
        saved = "";
        BaygoDashboard.clearChecklist();
        tuner.start(now);
        BaygoDashboard.log("follower auto-tune started");
    }

    /** At the end: every change in the log, the Tuning panel refreshed. */
    private void report() {
        reported = true;
        BaygoDashboard.log("follower auto-tune: " + tuner.getMessage());
        for (FollowerAutoTuner.StageResult result : tuner.getResults()) {
            BaygoDashboard.log("  " + result);
        }
        for (Map.Entry<String, Double> change : tuner.getChanges().entrySet()) {
            BaygoDashboard.log("  Follower/" + change.getKey() + " = " + change.getValue());
        }
        BaygoDashboard.tuning().touch();
    }

    private void save() {
        try {
            int count = BaygoDashboard.tuning().save();
            saved = "saved " + count + " values on the robot";
        } catch (IOException e) {
            saved = "could not save: " + e.getMessage();
        }
        BaygoDashboard.log(saved);
    }

    private void show() {
        BaygoDashboard.showFollower(follower);
        if (tuner == null) {
            telemetry.addLine("A: start the auto-tune.");
            telemetry.update();
            return;
        }
        FollowerAutoTuner.Stage stage = tuner.getStage();
        BaygoDashboard.put("autotune/stage", stage.name());
        BaygoDashboard.put("autotune/message", tuner.getMessage());
        if (!Double.isNaN(tuner.getLastCost())) {
            BaygoDashboard.put("autotune/cost", tuner.getLastCost());
        }
        if (!Double.isNaN(tuner.getBestCost())) {
            BaygoDashboard.put("autotune/best", tuner.getBestCost());
        }
        showCard();

        if (tuner.isRunning()) {
            telemetry.addData("stage", "%d of %d: %s", tuner.getStageNumber(), tuner.getStageCount(), stage);
            telemetry.addData("now", tuner.getMessage());
            double start = tuner.getStartCost();
            double best = tuner.getBestCost();
            if (!Double.isNaN(start) && !Double.isNaN(best) && start > 0) {
                telemetry.addData("so far", String.format(Locale.US, "%.0f %% better than at the start", 100 * (1 - best / start)));
            }
            telemetry.addLine("B: stop (keeps the best values found so far)");
        } else {
            telemetry.addData("result", tuner.getMessage());
            for (FollowerAutoTuner.StageResult result : tuner.getResults()) {
                telemetry.addLine(result.toString());
            }
            if (!tuner.getChanges().isEmpty()) {
                telemetry.addLine("The new values are live now. Y: save them on the robot.");
            }
            if (!saved.isEmpty()) {
                telemetry.addLine(saved);
            }
            telemetry.addLine("A: run it again.");
        }
        telemetry.update();
    }

    /** One checklist row per stage on the dashboard: waiting, running, passed or failed. */
    private void showCard() {
        List<FollowerAutoTuner.StageResult> results = tuner.getResults();
        String[] names = {"FRICTION", "HEADING", "TRANSLATIONAL", "DRIVE", "LOCK"};
        boolean[] chosen = {SETTINGS.tuneFriction, SETTINGS.tuneHeading, SETTINGS.tuneTranslational, SETTINGS.tuneDrive, SETTINGS.tuneLock};
        for (int i = 0; i < names.length; i++) {
            if (!chosen[i]) {
                BaygoDashboard.check(CARD, names[i], "SKIP", "switched off in Auto-Tune");
                continue;
            }
            FollowerAutoTuner.StageResult done = null;
            for (FollowerAutoTuner.StageResult result : results) {
                if (result.stage.name().equals(names[i])) {
                    done = result;
                }
            }
            if (done != null) {
                BaygoDashboard.check(CARD, names[i], done.ok ? "PASS" : "FAIL", done.before + " -> " + done.after);
            } else if (tuner.getStage().name().equals(names[i])) {
                BaygoDashboard.check(CARD, names[i], "RUN", tuner.getMessage());
            } else {
                BaygoDashboard.check(CARD, names[i], tuner.isRunning() ? "WAIT" : "SKIP", tuner.isRunning() ? "" : "not reached");
            }
        }
    }
}
