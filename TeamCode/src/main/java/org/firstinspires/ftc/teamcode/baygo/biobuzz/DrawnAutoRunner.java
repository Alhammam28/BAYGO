package org.firstinspires.ftc.teamcode.baygo.biobuzz;

import com.baymax.baygo.Baygo;
import com.baymax.baygo.actions.Action;
import com.baymax.baygo.actions.ActionRunner;
import com.baymax.baygo.actions.Actions;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.Markers;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzAutoPlan.Step;
import com.baymax.baygo.util.Alliance;
import com.baymax.baygo.util.MatchTimer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.baygo.BaygoConfig;
import org.firstinspires.ftc.teamcode.baygo.RobotVision;
import org.firstinspires.ftc.teamcode.baygo.Shooter;

import java.util.List;

/**
 * Runs an auto drawn in the dashboard's Visualizer ("Copy auto OpMode" writes a class in
 * teamcode/baygo/drawn that calls this). During INIT: X switches alliance (the drawing turns 180
 * degrees around the field centre, like the field itself), bumpers set a start delay. The steps
 * run exactly like BIOBUZZ Auto's; if time runs short the robot stops and drives to PARK.
 */
public final class DrawnAutoRunner {
    /** The drawn steps for one alliance; markers holds SPIN_UP, INTAKE_ON and the others. */
    public interface Plan {
        List<Step> steps(Side side, Markers markers);
    }

    /** Positions as drawn, turned around for the other alliance. */
    public static final class Side {
        private final Alliance alliance;
        private final boolean turned;

        Side(Alliance drawnFor, Alliance alliance) {
            this.alliance = alliance;
            this.turned = drawnFor != alliance;
        }

        /** A drawn pose (heading in degrees) on this alliance's side. */
        public Pose pose(double x, double y, double degrees) {
            Pose drawn = Pose.degrees(x, y, degrees);
            return turned ? drawn.rotate180(BioBuzz.FIELD_SIZE) : drawn;
        }

        public Vector2d point(double x, double y) {
            Vector2d drawn = new Vector2d(x, y);
            return turned ? drawn.rotate180(BioBuzz.FIELD_SIZE) : drawn;
        }

        /** A drawn heading in degrees, as radians on this side. */
        public double heading(double degrees) {
            return MathUtil.normalizeAngle(Math.toRadians(degrees) + (turned ? Math.PI : 0));
        }

        public Alliance alliance() {
            return alliance;
        }

        public boolean isTurned() {
            return turned;
        }
    }

    private DrawnAutoRunner() {
    }

    public static void run(LinearOpMode opMode, Alliance drawnFor, double startX, double startY, double startDegrees, Plan plan) {
        Alliance alliance = drawnFor;
        Side side = new Side(drawnFor, alliance);
        Follower follower = BaygoConfig.createFollower(opMode.hardwareMap);
        Shooter shooter = new Shooter(opMode.hardwareMap, true);
        RobotVision vision = new RobotVision(opMode.hardwareMap);
        BaygoRobot robot = BaygoConfig.robotFor(follower, alliance);
        robot.setStartingPose(side.pose(startX, startY, startDegrees));
        double delaySeconds = 0;

        while (opMode.opModeInInit()) {
            if (opMode.gamepad1.xWasPressed()) {
                alliance = alliance.opposite();
                side = new Side(drawnFor, alliance);
                robot = BaygoConfig.robotFor(follower, alliance);
                robot.setStartingPose(side.pose(startX, startY, startDegrees));
            }
            if (opMode.gamepad1.rightBumperWasPressed()) {
                delaySeconds = Math.min(15, delaySeconds + 1);
            }
            if (opMode.gamepad1.leftBumperWasPressed()) {
                delaySeconds = Math.max(0, delaySeconds - 1);
            }
            robot.update();
            opMode.telemetry.addLine(Baygo.banner());
            opMode.telemetry.addLine("Drawn auto (drawn for " + drawnFor + ")");
            opMode.telemetry.addData("[X] Alliance", alliance + (side.isTurned() ? " (turned around)" : ""));
            opMode.telemetry.addData("[Bumpers] Delay", "%.0f s", delaySeconds);
            opMode.telemetry.addData("Place robot at", side.pose(startX, startY, startDegrees));
            opMode.telemetry.addData("Shooter", shooter.status());
            opMode.telemetry.addData("Camera", vision.status());
            robot.addPreMatchChecks(opMode.telemetry);
            opMode.telemetry.update();
        }
        if (opMode.isStopRequested()) {
            vision.close();
            return;
        }

        final BaygoRobot activeRobot = robot;
        final Alliance activeAlliance = alliance;
        MatchTimer timer = MatchTimer.forAuto();
        AutoSteps steps = new AutoSteps(activeRobot, shooter, timer, BaygoConfig.AUTO);
        shooter.getShotCounter().setLoaded(shooter.getShotCounter().capacity);
        Action routine = Actions.sequence(
                Actions.waitSeconds(delaySeconds),
                steps.sequence(plan.steps(side, steps.markers())));
        Action withParkSafety = Actions.sequence(
                Actions.race(routine, Actions.waitUntil(() -> timer.remaining() < BaygoConfig.AUTO.parkReserve)),
                Actions.instant(() -> steps.setSpinning(false)),
                parkIfOutOfTime(activeRobot, activeAlliance, timer));

        ActionRunner runner = new ActionRunner();
        runner.run(withParkSafety);
        timer.start();
        while (opMode.opModeIsActive() && runner.isBusy()) {
            activeRobot.update();
            vision.update(activeRobot);
            runner.update();
            shooter.track(activeRobot, steps.isSpinning());
            opMode.telemetry.addData("Auto time left", timer.format());
            activeRobot.addTelemetry(opMode.telemetry);
            opMode.telemetry.addData("Shooter", shooter.status());
            opMode.telemetry.update();
        }
        shooter.stop();
        activeRobot.saveForTeleOp();
        vision.close();
    }

    /** A drawn auto ends where it was drawn; only when time ran out does the robot go to PARK. */
    private static Action parkIfOutOfTime(final BaygoRobot robot, final Alliance alliance, final MatchTimer timer) {
        return new Action() {
            private Action park;

            @Override
            public void start() {
                if (timer.remaining() < BaygoConfig.AUTO.parkReserve && !robot.isInLoadingZone()) {
                    final Follower follower = robot.getFollower();
                    final Pose parkPose = BioBuzz.forAlliance(BioBuzz.SPOTS.park(), alliance);
                    park = Actions.follow(follower, () -> BioBuzz.safePath(follower.getPose(), parkPose, alliance));
                    park.start();
                }
            }

            @Override
            public boolean update() {
                return park == null || park.update();
            }

            @Override
            public void end(boolean interrupted) {
                if (park != null) {
                    park.end(interrupted);
                }
            }
        };
    }
}
