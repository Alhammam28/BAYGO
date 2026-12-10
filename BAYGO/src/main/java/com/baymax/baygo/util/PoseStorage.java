package com.baymax.baygo.util;

import com.baymax.baygo.geometry.Pose;

/** Carries the robot pose from autonomous into TeleOp (static fields survive between OpModes). */
public final class PoseStorage {
    public static volatile Pose currentPose = Pose.ZERO;

    private PoseStorage() {
    }
}
