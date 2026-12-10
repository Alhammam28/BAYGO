package org.firstinspires.ftc.teamcode.baygo;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.robot.BaygoRobot;
import com.baymax.baygo.season.biobuzz.Hive;
import com.baymax.baygo.vision.TagLayout;
import com.baymax.baygo.vision.TagObservation;
import com.baymax.baygo.vision.TagVision;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Locale;

/**
 * AprilTags on R2: pulls the odometry back onto the field and reads which CELL of your HIVE is up
 * (so a TIP is noticed even when nobody presses X). Without "Webcam 1" in the robot configuration
 * it does nothing, so every OpMode can always create one.
 * <pre>
 * RobotVision vision = new RobotVision(hardwareMap);
 * loop: robot.update(); vision.update(robot);
 * </pre>
 */
public class RobotVision {
    @Tune(help = "Correct the odometry with AprilTags")
    public static boolean correctPose = true;
    @Tune(help = "Read which CELL is up from the tags")
    public static boolean readHive = true;
    @Tune(min = 0, max = 120, step = 5, help = "No pose corrections while driving faster than this, in/s")
    public static double maxCorrectionSpeed = 30;
    @Tune(min = 0, max = 720, step = 10, degrees = true, help = "No pose corrections while turning faster than this, per second")
    public static double maxCorrectionTurnRate = Math.toRadians(90);

    private final TagCamera camera;
    private final TagVision vision;
    private Hive.Cell appliedUp;

    public RobotVision(HardwareMap hardwareMap) {
        camera = TagCamera.create(hardwareMap, TagCamera.DEFAULT_NAME);
        vision = camera == null ? null
                : new TagVision(camera, BaygoConfig.TAGS, BaygoConfig.CAMERA, BaygoConfig.TAG_FIX);
    }

    public boolean isAvailable() {
        return vision != null;
    }

    public TagVision getVision() {
        return vision;
    }

    /** Call every loop after robot.update(). */
    public void update(BaygoRobot robot) {
        if (vision == null) {
            return;
        }
        Follower follower = robot.getFollower();
        Pose velocity = follower.getVelocity();
        boolean steady = Math.hypot(velocity.x, velocity.y) <= maxCorrectionSpeed
                && Math.abs(velocity.heading) <= maxCorrectionTurnRate;
        Pose corrected = vision.update(follower.getPose(), System.nanoTime() * 1e-9, correctPose && steady);
        if (corrected != null) {
            follower.setPose(corrected);
        }
        if (readHive) {
            readHiveState(robot);
        }
    }

    /** Uses the detector's confirmed state while this HIVE's tags are in view. */
    private void readHiveState(BaygoRobot robot) {
        boolean red = robot.getAlliance().isRed();
        TagLayout.Cell near = red ? TagLayout.Cell.RED_NEAR : TagLayout.Cell.BLUE_NEAR;
        Boolean nearUp = vision.hive.isUp(near);
        if (nearUp == null) {
            return;
        }
        boolean inView = false;
        for (TagObservation tag : vision.getLastSeen()) {
            TagLayout.Cell cell = TagLayout.Cell.of(tag.id);
            inView |= cell != null && cell.isRed() == red;
        }
        Hive.Cell up = nearUp ? Hive.Cell.NEAR : Hive.Cell.FAR;
        Hive hive = robot.getHive();
        if ((inView || up != appliedUp) && hive.getUpCell() != up) {
            hive.setUpCell(up);
            BaygoDashboard.log("AprilTags: the " + up + " CELL is up");
        }
        appliedUp = up;
    }

    public String status() {
        if (vision == null) {
            return "no camera (add \"" + TagCamera.DEFAULT_NAME + "\" to the configuration)";
        }
        return String.format(Locale.US, "%s, %.0f fps, %d tags, %d fixes", camera.getState(), camera.getFps(),
                vision.getLastSeen().size(), vision.relocalizer.getCorrections());
    }

    public void close() {
        if (camera != null) {
            camera.close();
        }
    }
}
