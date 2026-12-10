package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;

/** Velocity from successive poses, lightly smoothed. */
public class VelocityEstimator {
    private final double smoothing;
    private Pose lastPose;
    private double lastTime;
    private Pose velocity = Pose.ZERO;

    /** @param smoothing 0 = raw differences, 0.9 = heavy smoothing (more lag) */
    public VelocityEstimator(double smoothing) {
        this.smoothing = MathUtil.clamp(smoothing, 0, 0.95);
    }

    public Pose update(Pose pose, double timeSeconds) {
        if (lastPose == null) {
            lastPose = pose;
            lastTime = timeSeconds;
            return velocity;
        }
        double dt = timeSeconds - lastTime;
        if (dt < 1e-4) {
            return velocity;
        }
        double vx = (pose.x - lastPose.x) / dt;
        double vy = (pose.y - lastPose.y) / dt;
        double omega = MathUtil.angleDifference(pose.heading, lastPose.heading) / dt;
        velocity = new Pose(blend(velocity.x, vx), blend(velocity.y, vy), blend(velocity.heading, omega));
        lastPose = pose;
        lastTime = timeSeconds;
        return velocity;
    }

    public Pose getVelocity() {
        return velocity;
    }

    /** Forget the history, for example after the pose was set by hand. */
    public void reset() {
        lastPose = null;
        velocity = Pose.ZERO;
    }

    private double blend(double previous, double measured) {
        return smoothing * previous + (1 - smoothing) * measured;
    }
}
