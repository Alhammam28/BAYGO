package org.firstinspires.ftc.teamcode.baygo;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.PathVisualizer;
import com.baymax.baygo.dashboard.Tunable;
import com.baymax.baygo.drive.MecanumConstants;
import com.baymax.baygo.drive.MecanumDrivetrain;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.hardware.MotorModel;
import com.baymax.baygo.hardware.PartInfo;
import com.baymax.baygo.hardware.ServoModel;
import com.baymax.baygo.localization.PinpointConstants;
import com.baymax.baygo.localization.PinpointLocalizer;
import com.baymax.baygo.mechanisms.Flywheel;
import com.baymax.baygo.mechanisms.PositionMechanism;
import com.baymax.baygo.mechanisms.StallGuard;
import com.baymax.baygo.mechanisms.Turret;
import com.baymax.baygo.mechanisms.VelocityMechanism;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.robot.DriverControls;
import com.baymax.baygo.robot.SpotLock;
import com.baymax.baygo.season.biobuzz.AutoTiming;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzFieldRules;
import com.baymax.baygo.season.biobuzz.BioBuzzPlanner;
import com.baymax.baygo.shooting.ShotCounter;
import com.baymax.baygo.shooting.ShotReadiness;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.shooting.ShotTable;
import com.baymax.baygo.sim.SimModel;
import com.baymax.baygo.teleop.GamepadButton;
import com.baymax.baygo.util.Alliance;
import com.baymax.baygo.vision.CameraMount;
import com.baymax.baygo.vision.TagLayout;
import com.baymax.baygo.vision.TagRelocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * BAYMAX R2 settings for BAYGO. Everything here can also be changed live from the BAYGO Dashboard
 * (http://192.168.43.1:8099): "Save on robot" keeps the values, "Copy Java" gives the lines to
 * paste back into this file.
 */
public final class BaygoConfig {
    /**
     * Device names of the "BAYMAX R2" robot configuration
     * (TeamCode/src/main/res/xml/baymax_r2.xml, made from the R2 CAD).
     */
    public static final class Names {
        // Control Hub
        public static final String FRONT_LEFT = "frontLeft";    // motor 0, 435 rpm Yellow Jacket
        public static final String BACK_LEFT = "backLeft";      // motor 1, 435 rpm Yellow Jacket
        public static final String FRONT_RIGHT = "frontRight";  // motor 2, 435 rpm Yellow Jacket
        public static final String BACK_RIGHT = "backRight";    // motor 3, 435 rpm Yellow Jacket
        public static final String GATE = "gate";               // servo 0, goBILDA 2000 ball stop (99)
        public static final String PINPOINT = "pinpoint";       // I2C bus 1, Pinpoint V2
        // Expansion Hub (address 2)
        public static final String FLYWHEEL = "flywheel";       // motor 0, goBILDA 5000 bare motor, direct (83)
        public static final String TURRET = "turret";           // motor 1, 1620 rpm, 14T to 139T ring (84)
        public static final String KICKER = "kicker";           // motor 2, 1620 rpm, rear Gecko kicker (100)
        public static final String INTAKE = "intake";           // motor 3, front roller + collection rows (97, 98)

        private Names() {
        }
    }

    /** Check the directions with "BAYGO 0 - Hardware Check" and "BAYGO 1 - Motor Directions". */
    public static final MecanumConstants DRIVE = new MecanumConstants()
            .frontLeft(Names.FRONT_LEFT, DcMotorSimple.Direction.REVERSE)
            .backLeft(Names.BACK_LEFT, DcMotorSimple.Direction.REVERSE)
            .frontRight(Names.FRONT_RIGHT, DcMotorSimple.Direction.FORWARD)
            .backRight(Names.BACK_RIGHT, DcMotorSimple.Direction.FORWARD)
            .motors(MotorModel.GOBILDA_435_RPM, 104 / 25.4, 1)   // 435 rpm Yellow Jackets on 104 mm GripForce wheels
            .strafeMultiplier(1.2);                  // "BAYGO 3 - Velocity Tuner"

    /**
     * Pod positions measured in the R2 CAD ("78W Installed odometry") from the centre of the four
     * GripForce wheels. Forward pod: the LEFT pod (98 mm left of centre). If the RIGHT forward pod
     * is the one plugged into the Pinpoint X port, use forwardPodY(-2.44) instead.
     */
    public static final PinpointConstants PINPOINT = new PinpointConstants()
            .hardwareName(Names.PINPOINT)
            .podType(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardPodY(3.86)                      // 98.0 mm left of centre
            .strafePodX(-3.92)                      // 99.5 mm behind centre
            .encoderDirections(                     // check with "BAYGO 2 - Localization Test"
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static final FollowerConstants FOLLOWER = new FollowerConstants()
            .maxVelocity(75)                        // "BAYGO 3" (435 rpm, 104 mm wheels: about 93 in/s free speed)
            .brakingDeceleration(60)                // "BAYGO 4 - Braking Tuner"
            .translationalPIDF(0.12, 0, 0.008, 0.04) // "BAYGO 5 - PID Tuner" or the dashboard
            .headingPIDF(1.2, 0, 0.06, 0.02)
            .drivePIDF(0.03, 0, 0, 0.05)
            .lockTranslationalPIDF(0.2, 0.1, 0.02, 0.05)   // spot lock: how hard it pushes back (inches)
            .lockHeadingPIDF(2.0, 0.2, 0.15, 0.03)         // spot lock heading (radians)
            .brakingStrength(2.0)
            .centripetalScaling(0.004);

    /**
     * Shooter geometry from the R2 CAD: the turret axis (84B ASL140 bearing) is 1.28 in behind the
     * centre of rotation. Launch height is an estimate from the CAD head; measure it.
     * Fill the speed table with "BAYGO 6 - Shot Tuner": .speed(distanceInches, flywheelRpm)
     */
    public static final ShotSolver SHOT = new ShotSolver()
            .shooterOffset(-1.28, 0)
            .launchHeight(12);

    /**
     * Driving feel, buttons and shooting window for BaygoRobot.drive(gamepad1, gamepad2).
     * Spot buttons: the robot drives to the spot by itself and locks there, pushing back when it is
     * shoved; the same button again gives it back. Up to 4, each on gamepad 1 or 2, going to
     * SHOOTING, PARK, WALL_FLOWER, FAR_FLOWER, HERE or a FIXED spot (fixedSpotButton). All of it is
     * also on the dashboard: Tuning, "Controls/lock".
     */
    public static final DriverControls CONTROLS = new DriverControls()
            .slowPower(0.4)
            .shootingSpot(36, 9)
            .shotRange(20, 80)
            .spotButton(1, 1, GamepadButton.A, SpotLock.Spot.SHOOTING)               // gamepad1 A
            .spotButton(2, 1, GamepadButton.B, SpotLock.Spot.PARK)                   // gamepad1 B
            .spotButton(3, 1, GamepadButton.RIGHT_STICK_BUTTON, SpotLock.Spot.HERE)  // gamepad1 R3: lock where it is
            .spotDriving(60, 150, 0);   // top speed in/s, speed-up in/s^2, slow-down in/s^2 (0 = Follower braking)

    /** gamepad2 buttons of the BIOBUZZ TeleOp (dashboard group "Operator"). */
    public static final OperatorButtons OPERATOR = new OperatorButtons();

    /**
     * goBILDA 5000-series bare motor (28 ticks per turn) driving the Rhino wheel directly.
     * Start values: kV = 1 / 5800 RPM; tune kV first with kP = 0, then add kP (dashboard "Flywheel" graph).
     * A second motor on the same wheel: add .motor("flywheel2", DcMotorSimple.Direction.REVERSE)
     * (or type its name on the dashboard: Flywheel/motors/motor2/name). Every motor's direction
     * flips on the dashboard (Flywheel/motors/motorN/reversed) or with "BAYGO 13 - Mechanism Tuner".
     */
    public static final Flywheel.Config FLYWHEEL = new Flywheel.Config()
            .motors(Names.FLYWHEEL)
            .model(MotorModel.GOBILDA_6000_RPM)     // bare 6000 rpm motor: 28 ticks per turn
            .readyTolerance(75)
            .gains(1.0 / 5800, 0.03, 0.0006, 0, 0);

    /**
     * 1620 rpm Yellow Jacket (103.8 ticks per output turn), 14T pinion on the 139T ring (84C/84D).
     * Set the real travel limits by hand with "BAYGO 14 - Zero & Limits" (saved on the robot).
     */
    public static final Turret.Config TURRET = new Turret.Config()
            .motor(Names.TURRET, DcMotorSimple.Direction.FORWARD)
            .model(MotorModel.GOBILDA_1620_RPM, 14.0 / 139.0)
            .limits(Math.toRadians(-180), Math.toRadians(180));

    /**
     * Front roller + collection rows (97, 98). POWER: plain power like before. Switch "control" to
     * VELOCITY on the dashboard to hold runRpm under load (needs the motor's encoder cable).
     * Two motors: .motor("intake2", DcMotorSimple.Direction.REVERSE).
     */
    public static final VelocityMechanism.Config INTAKE = new VelocityMechanism.Config()
            .motor(Names.INTAKE, DcMotorSimple.Direction.FORWARD)
            .model(MotorModel.GOBILDA_1150_RPM, 1)  // assumed 1150 rpm: change if R2's intake motor differs
            .power(1.0)                             // run(1) = full power
            .feedforward(0.03, 1.0 / 1150, 0)
            .pid(0.002, 0, 0)
            .pushBack(true);

    /** Rear Gecko kicker (100), 1620 rpm motor. POWER like before; VELOCITY holds runRpm. */
    public static final VelocityMechanism.Config KICKER = new VelocityMechanism.Config()
            .motor(Names.KICKER, DcMotorSimple.Direction.FORWARD)
            .model(MotorModel.GOBILDA_1620_RPM, 1)
            .power(1.0)
            .feedforward(0.03, 1.0 / 1620, 0)
            .pid(0.002, 0, 0)
            .pushBack(true);

    /**
     * A slide or lift (R2 has none: this is ready for when you add one). Put the motor names here,
     * or type them on the dashboard (Slide/motors/motor1/name, motor2...) and restart the OpMode.
     * Example for two 312 rpm motors on a 1.5 in spool, the right one mounted mirrored:
     * .motor("slideLeft").motor("slideRight", true).spool(MotorModel.GOBILDA_312_RPM, 1, 1.5).limits(0, 30)
     */
    public static final PositionMechanism.Config SLIDE = new PositionMechanism.Config()
            .spool(MotorModel.GOBILDA_312_RPM, 1, 1.5)
            .limits(0, 30)
            .pidf(0.15, 0, 0.008, 0.03)
            .elevator(0.1)
            .profile(30, 120);

    /** Autonomous timing (seconds). */
    public static final AutoTiming AUTO = new AutoTiming();

    /**
     * When a shot may go: flywheel at speed, turret on target, robot slow, in range, CELL up.
     * autoFire = true feeds by itself as soon as all of that holds (TeleOp: gamepad2 Y toggles it).
     */
    public static final ShotReadiness READY = new ShotReadiness();

    /** Counts balls shot from the flywheel speed dips (no sensor). capacity = balls R2 holds. */
    public static final ShotCounter SHOT_COUNTER = new ShotCounter();

    /** Unjams the intake and the kicker when their motor current says they are stuck. */
    public static final StallGuard INTAKE_GUARD = new StallGuard();
    public static final StallGuard KICKER_GUARD = new StallGuard();

    /**
     * AprilTag webcam, "Webcam 1" in the robot configuration (optional: without it everything
     * runs on odometry alone). Measure it on R2: ahead/left of the centre of rotation, lens height,
     * yaw, and the upward tilt (the BIOBUZZ tags hang under the CELLS, so it has to look up).
     */
    public static final CameraMount CAMERA = new CameraMount();

    /** BIOBUZZ CELL tags. Measure the cluster geometry with "BAYGO 11 - Tag Calibration". */
    public static final TagLayout TAGS = new TagLayout();
    public static final TagRelocalizer.Settings TAG_FIX = new TagRelocalizer.Settings();

    /** The simulated R2 used by the planner, Visualizer and practice ("BAYGO 8 - Auto-Tune Drive" measures it). */
    public static final SimModel SIM = SimModel.DEFAULT;

    private BaygoConfig() {
    }

    /** Everything in one object: follower, HIVE, shot math, driving. */
    public static BaygoRobot createRobot(HardwareMap hardwareMap, Alliance alliance) {
        return robotFor(createFollower(hardwareMap), alliance);
    }

    /** Same, reusing an existing follower (cheap: use it to switch alliance during INIT). */
    public static BaygoRobot robotFor(Follower follower, Alliance alliance) {
        return new BaygoRobot(follower, alliance, SHOT, CONTROLS);
    }

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, PINPOINT),
                new MecanumDrivetrain(hardwareMap, DRIVE),
                FOLLOWER);
    }

    /**
     * Puts every setting on the BAYGO Dashboard, in sections, and the robot's motors and servos on
     * its Hardware tab. Safe to call again (BaygoDashboardSetup calls it). Group names are the
     * saved values' ids: keep them when you move things around.
     */
    public static void registerTuning() {
        // Drive and localization
        BaygoDashboard.tune("Follower", "BaygoConfig.FOLLOWER", FOLLOWER);
        BaygoDashboard.tune("Drive", "BaygoConfig.DRIVE", DRIVE);
        BaygoDashboard.tune("Localization", "BaygoConfig.PINPOINT", PINPOINT);
        // Driver controls (spot lock, chips, BAYMAX)
        BaygoDashboard.tune("Controls", "BaygoConfig.CONTROLS", CONTROLS);
        BaygoDashboard.tune("Operator", "BaygoConfig.OPERATOR", OPERATOR);
        // Mechanisms
        BaygoDashboard.tune("Flywheel", "BaygoConfig.FLYWHEEL", FLYWHEEL);
        BaygoDashboard.tune("Turret", "BaygoConfig.TURRET", TURRET);
        BaygoDashboard.tune("Intake", "BaygoConfig.INTAKE", INTAKE);
        BaygoDashboard.tune("Kicker", "BaygoConfig.KICKER", KICKER);
        BaygoDashboard.tune("Slide", "BaygoConfig.SLIDE", SLIDE);
        BaygoDashboard.tune("IntakeGuard", "BaygoConfig.INTAKE_GUARD", INTAKE_GUARD);
        BaygoDashboard.tune("KickerGuard", "BaygoConfig.KICKER_GUARD", KICKER_GUARD);
        // Shooting
        BaygoDashboard.tuneStatics("Shooter", "Shooter", Shooter.class);
        BaygoDashboard.tune("Shot", "BaygoConfig.SHOT", SHOT);
        registerShotTable();
        BaygoDashboard.tune("Readiness", "BaygoConfig.READY", READY);
        BaygoDashboard.tune("ShotCounter", "BaygoConfig.SHOT_COUNTER", SHOT_COUNTER);
        // Autonomous
        BaygoDashboard.tune("Auto", "BaygoConfig.AUTO", AUTO);
        BaygoDashboard.tune("Spots", "BioBuzz.SPOTS", BioBuzz.SPOTS);
        // Vision
        BaygoDashboard.tune("Camera", "BaygoConfig.CAMERA", CAMERA);
        BaygoDashboard.tune("Tags", "BaygoConfig.TAGS", TAGS);
        BaygoDashboard.tune("TagFix", "BaygoConfig.TAG_FIX", TAG_FIX);
        BaygoDashboard.tuneStatics("Vision", "RobotVision", RobotVision.class);
        // Simulation
        BaygoDashboard.tune("Simulator", "BaygoConfig.SIM", SIM);

        BaygoDashboard.section("Drive and localization", "Follower", "Drive", "Localization");
        BaygoDashboard.section("Driver controls", "Controls", "Operator");
        BaygoDashboard.section("Mechanisms", "Flywheel", "Turret", "Intake", "Kicker", "Slide", "IntakeGuard", "KickerGuard");
        BaygoDashboard.section("Shooting", "Shooter", "Shot", "Readiness", "ShotCounter");
        BaygoDashboard.section("Autonomous", "Auto", "Spots");
        BaygoDashboard.section("Vision", "Camera", "Tags", "TagFix", "Vision");
        BaygoDashboard.section("Simulation", "Simulator");

        BaygoDashboard.part("Drive", DRIVE);
        BaygoDashboard.part("Flywheel", FLYWHEEL);
        BaygoDashboard.part("Turret", TURRET);
        BaygoDashboard.part("Intake", INTAKE);
        BaygoDashboard.part("Kicker", KICKER);
        BaygoDashboard.part("Slide (not on R2 yet)", SLIDE);
        BaygoDashboard.part("Gate", GATE_INFO);
    }

    /** The gate servo (99): a goBILDA 2000 series servo; positions in Shooter.gateOpen / gateClosed. */
    public static final ServoModel GATE_SERVO = ServoModel.GOBILDA_TORQUE;

    private static final PartInfo GATE_INFO = () -> {
        Map<String, Object> info = new LinkedHashMap<>();
        info.put("servo", GATE_SERVO.label + " (check which 2000 series servo R2 has)");
        info.put("travel", String.format(Locale.US, "%.0f deg over %.0f to %.0f us", GATE_SERVO.rangeDegrees,
                GATE_SERVO.pulseMinUs, GATE_SERVO.pulseMaxUs));
        info.put("speed (6 V)", String.format(Locale.US, "%.2f s per 60 deg", GATE_SERVO.secondsPer60));
        info.put("torque (6 V)", String.format(Locale.US, "%.1f kg cm", GATE_SERVO.torqueKgCm));
        info.put("open / closed", String.format(Locale.US, "%.3f / %.3f (BAYGO 14 sets them)", Shooter.gateOpen, Shooter.gateClosed));
        return info;
    };

    /** The dashboard's Auto Planner with these settings (the plan changes as they are tuned). */
    public static BioBuzzPlanner planner() {
        BioBuzzPlanner planner = new BioBuzzPlanner(FOLLOWER, CONTROLS, AUTO);
        planner.strafeMultiplier = DRIVE.strafeMultiplier;
        return planner;
    }

    /** The dashboard's path Visualizer: draw a path or a whole auto, see it driven with these settings, copy the Java. */
    public static PathVisualizer visualizer() {
        return new PathVisualizer(FOLLOWER, DRIVE.strafeMultiplier, new BioBuzzFieldRules(CONTROLS, AUTO));
    }

    /** One dashboard value per calibration point of the flywheel table (call again after adding points). */
    public static void registerShotTable() {
        final ShotTable table = SHOT.speedTable;
        for (int i = 0; i < table.size(); i++) {
            final int index = i;
            BaygoDashboard.tune(Tunable.ofNumber("Shot/table",
                            String.format(Locale.US, "%.0f in", table.distanceAt(index)),
                            () -> table.valueAt(index),
                            value -> table.setValueAt(index, value))
                    .help("Flywheel RPM at this distance")
                    .step(10));
        }
    }
}
