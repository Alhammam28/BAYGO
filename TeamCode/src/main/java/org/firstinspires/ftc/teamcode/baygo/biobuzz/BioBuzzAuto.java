package org.firstinspires.ftc.teamcode.baygo.biobuzz;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.Baygo;
import com.baymax.baygo.actions.Action;
import com.baymax.baygo.actions.ActionRunner;
import com.baymax.baygo.actions.Actions;
import com.baymax.baygo.baymax.Baymax;
import com.baymax.baygo.baymax.FistBump;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.season.biobuzz.AutoTiming;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Routine;
import com.baymax.baygo.season.biobuzz.BioBuzzPaths;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.util.Alliance;
import com.baymax.baygo.util.MatchTimer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.RobotVision;
import org.firstinspires.ftc.teamcode.baygo.Shooter;


/**
 * BIOBUZZ autonomous with a menu during INIT (gamepad1):
 * X = alliance, D-pad left/right = start position, D-pad up/down = routine, bumpers = start delay.
 *
 * <p>FULL (alone): shoot the 4 pre-loads into the upward CELL (TIP, 20 pts), pull POLLEN from the
 * wall FLOWER, shoot them into the other CELL from the other side, then PARK in the LOADING ZONE.
 * <p>With a partner, split the field: CYCLE starts on the CELL_SIDE and never leaves that half
 * (shoot, reload at the wall FLOWER, come back and shoot again once the partner's TIP has raised
 * this CELL again). SUPPORT starts on the OTHER_SIDE: load up at the FLOWER on the second CELL's
 * half, wait for the first TIP to raise that CELL, shoot from right there (the turret aims), then
 * PARK on the same half. Agree on the two TIP times below with your partner.
 * The turret aims by field half, so each spot aims at the CELL that faces it.
 * Whatever the routine, the robot heads for PARK when only a few seconds are left.
 * Point the turret forward before pressing INIT.
 * <p>The routines are the steps of {@link BioBuzzAutoPlan}: the dashboard's Auto Planner simulates
 * exactly these steps, so check a routine there before running it. With a webcam ("Webcam 1") the
 * AprilTags correct the pose and read the HIVE state while it runs. When every step is done before
 * the buzzer, BAYMAX gives the drivers a fist bump (ba-la-la-la-la).
 */
@Autonomous(name = "BIOBUZZ Auto", group = "BAYGO")
public class BioBuzzAuto extends LinearOpMode {
    /** Timing lives in BaygoConfig.AUTO so it can be tuned from the dashboard ("Auto" group). */
    private static final AutoTiming TIMING = BaygoConfig.AUTO;

    private Alliance alliance = Alliance.RED;
    private StartPosition start = StartPosition.CELL_SIDE;
    private Routine routine = Routine.FULL;
    private double delaySeconds;

    @Override
    public void runOpMode() {
        Follower follower = BaygoConfig.createFollower(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap, true);
        RobotVision vision = new RobotVision(hardwareMap);
        BaygoRobot robot = BaygoConfig.robotFor(follower, alliance);
        robot.setStartingPose(start.pose(alliance));

        while (opModeInInit()) {
            boolean placementChanged = false;
            if (gamepad1.xWasPressed()) {
                alliance = alliance.opposite();
                placementChanged = true;
            }
            if (gamepad1.dpadRightWasPressed()) {
                start = start.next();
                placementChanged = true;
            }
            if (gamepad1.dpadLeftWasPressed()) {
                start = start.previous();
                placementChanged = true;
            }
            if (gamepad1.dpadUpWasPressed()) {
                routine = Routine.values()[(routine.ordinal() + 1) % Routine.values().length];
            }
            if (gamepad1.dpadDownWasPressed()) {
                routine = Routine.values()[(routine.ordinal() + Routine.values().length - 1) % Routine.values().length];
            }
            if (gamepad1.rightBumperWasPressed()) {
                delaySeconds = Math.min(15, delaySeconds + 1);
            }
            if (gamepad1.leftBumperWasPressed()) {
                delaySeconds = Math.max(0, delaySeconds - 1);
            }
            if (gamepad1.yWasPressed()) {
                BaygoDashboard.nextBattery();   // battery book: which numbered battery is in
            }
            if (placementChanged) {
                robot = BaygoConfig.robotFor(follower, alliance);
                robot.setStartingPose(start.pose(alliance));
            }
            robot.update();

            telemetry.addLine(Baygo.banner());
            telemetry.addLine("BIOBUZZ Auto - choose with gamepad1");
            telemetry.addData("[X] Alliance", alliance);
            telemetry.addData("[D-pad L/R] Start", "%s (%s)", start, start.wallName(alliance));
            telemetry.addData("[D-pad U/D] Routine", routine);
            telemetry.addLine("Alliance: CYCLE from CELL_SIDE + partner SUPPORT from OTHER_SIDE");
            telemetry.addLine("Alone: FULL");
            telemetry.addData("[Bumpers] Delay", "%.0f s", delaySeconds);
            telemetry.addData("Place robot at", start.pose(alliance));
            telemetry.addData("Shooter", shooter.status());
            telemetry.addData("Camera", vision.status());
            robot.addBattery(telemetry);
            robot.baymax().addCheckup(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            vision.close();
            return;
        }

        BioBuzzPaths paths = new BioBuzzPaths(alliance, BaygoConfig.CONTROLS.shotDistance, BaygoConfig.CONTROLS.shotSideways);
        MatchTimer timer = MatchTimer.forAuto();
        BaygoRobot activeRobot = robot;
        AutoSteps steps = new AutoSteps(activeRobot, shooter, timer, TIMING);
        shooter.getShotCounter().setLoaded(shooter.getShotCounter().capacity);
        Action plan = Actions.sequence(
                Actions.waitSeconds(delaySeconds),
                steps.sequence(BioBuzzAutoPlan.steps(routine, paths, start, TIMING)));
        Action withParkSafety = Actions.sequence(
                Actions.race(plan, Actions.waitUntil(() -> timer.remaining() < TIMING.parkReserve)),
                Actions.instant(() -> steps.setSpinning(false)),
                Actions.follow(follower, () -> BioBuzz.safePath(follower.getPose(), parkPose(paths), alliance)));

        ActionRunner runner = new ActionRunner();
        runner.run(withParkSafety);
        timer.start();
        while (opModeIsActive() && runner.isBusy()) {
            activeRobot.update();
            vision.update(activeRobot);
            runner.update();
            shooter.track(activeRobot, steps.isSpinning());
            telemetry.addData("Auto time left", timer.format());
            activeRobot.addTelemetry(telemetry);
            telemetry.addData("Shooter", shooter.status());
            telemetry.update();
        }
        shooter.stop();
        activeRobot.saveForTeleOp();
        if (opModeIsActive() && !runner.isBusy()) {
            // Every step done before the buzzer: a fist bump for the drivers. Ba-la-la-la-la.
            FistBump.play(gamepad1, gamepad2);
            activeRobot.baymax().fistBump();
            double until = getRuntime() + FistBump.durationMs() / 1000.0;
            while (opModeIsActive() && getRuntime() < until) {
                activeRobot.update();
                telemetry.addLine(Baymax.FIST_BUMP);
                telemetry.update();
            }
        }
        vision.close();
    }

    /** CYCLE and SUPPORT share the LOADING ZONE, so each takes its own half of it. */
    private Pose parkPose(BioBuzzPaths paths) {
        return BioBuzzAutoPlan.parkPose(routine, paths);
    }
}
