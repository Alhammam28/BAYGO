package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

/** Dead-wheel math shared by the encoder localizers. Distances in inches, angles in radians. */
public final class Odometry {
    private Odometry() {
    }

    /**
     * Moves a pose by a robot-relative step (forward, left, turn), assuming the robot drove a
     * constant-curvature arc during the step. This is more accurate than adding straight lines.
     */
    public static Pose integrate(Pose pose, double forward, double left, double turn) {
        double sinTerm;
        double cosTerm;
        if (Math.abs(turn) < 1e-6) {
            sinTerm = 1 - turn * turn / 6;
            cosTerm = turn / 2;
        } else {
            sinTerm = Math.sin(turn) / turn;
            cosTerm = (1 - Math.cos(turn)) / turn;
        }
        Vector2d robotStep = new Vector2d(sinTerm * forward - cosTerm * left, cosTerm * forward + sinTerm * left);
        Vector2d fieldStep = robotStep.rotate(pose.heading);
        return new Pose(pose.x + fieldStep.x, pose.y + fieldStep.y, MathUtil.normalizeAngle(pose.heading + turn));
    }

    /**
     * Robot motion {forward, left, turn} from three pods: two parallel pods (left and right of the
     * centre) and one sideways pod.
     *
     * @param leftPodY   sideways position of the left pod (inches, left positive)
     * @param rightPodY  sideways position of the right pod (inches, negative when right of centre)
     * @param strafePodX forward position of the sideways pod (inches, forward positive)
     */
    public static double[] threeWheelStep(double leftDistance, double rightDistance, double strafeDistance,
                                          double leftPodY, double rightPodY, double strafePodX) {
        double turn = (rightDistance - leftDistance) / (leftPodY - rightPodY);
        double forward = leftDistance + leftPodY * turn;
        double left = strafeDistance - strafePodX * turn;
        return new double[] {forward, left, turn};
    }

    /** Robot motion {forward, left} from one forward pod, one sideways pod and a known turn (IMU). */
    public static double[] twoWheelStep(double forwardDistance, double strafeDistance, double turn,
                                        double forwardPodY, double strafePodX) {
        return new double[] {forwardDistance + forwardPodY * turn, strafeDistance - strafePodX * turn};
    }
}
