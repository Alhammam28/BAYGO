package com.baymax.baygo.vision;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.geometry.Pose;

/**
 * Where the camera sits on the robot and where it looks. Robot frame: x forward, y left, z up,
 * inches from the robot centre on the floor. Yaw turns the camera left, pitch tilts it up
 * (BIOBUZZ tags face down from under the CELLS, so the camera has to look up).
 */
public class CameraMount {
    @Tune(min = -12, max = 12, step = 0.25, help = "Camera ahead of the robot centre")
    public double forward = 0;
    @Tune(min = -12, max = 12, step = 0.25, help = "Camera left of the robot centre")
    public double left = 0;
    @Tune(min = 0, max = 30, step = 0.25, help = "Camera lens height above the floor")
    public double height = 12;
    @Tune(min = -180, max = 180, step = 1, degrees = true, help = "Camera turned left of the robot front")
    public double yaw = 0;
    @Tune(min = -10, max = 90, step = 1, degrees = true, help = "Camera tilted up")
    public double pitch = Math.toRadians(40);

    /**
     * A tag seen by the camera (FTC ftcPose: x right, y out of the lens, z up from the lens) in the
     * robot frame: {forward, left, up from the floor}.
     */
    public double[] toRobot(double cameraX, double cameraY, double cameraZ) {
        double ahead = cameraY * Math.cos(pitch) - cameraZ * Math.sin(pitch);
        double up = cameraY * Math.sin(pitch) + cameraZ * Math.cos(pitch);
        double leftOfCamera = -cameraX;
        double robotX = forward + ahead * Math.cos(yaw) - leftOfCamera * Math.sin(yaw);
        double robotY = left + ahead * Math.sin(yaw) + leftOfCamera * Math.cos(yaw);
        return new double[] {robotX, robotY, height + up};
    }

    /** The reverse: a field point as the camera would report it {x right, y out, z up}. */
    public double[] toCamera(Pose robot, double fieldX, double fieldY, double fieldZ) {
        double dx = fieldX - robot.x;
        double dy = fieldY - robot.y;
        double cos = Math.cos(robot.heading);
        double sin = Math.sin(robot.heading);
        double robotX = dx * cos + dy * sin - forward;
        double robotY = -dx * sin + dy * cos - left;
        double ahead = robotX * Math.cos(yaw) + robotY * Math.sin(yaw);
        double leftOfCamera = -robotX * Math.sin(yaw) + robotY * Math.cos(yaw);
        double up = fieldZ - height;
        double cameraY = ahead * Math.cos(pitch) + up * Math.sin(pitch);
        double cameraZ = -ahead * Math.sin(pitch) + up * Math.cos(pitch);
        return new double[] {-leftOfCamera, cameraY, cameraZ};
    }
}
