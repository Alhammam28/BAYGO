package com.baymax.baygo.util;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Standard follower readout for the Driver Station. */
public final class BaygoTelemetry {
    /** Average loop time above this (seconds) gets a warning. */
    public static double SLOW_LOOP = 0.04;

    private BaygoTelemetry() {
    }

    public static void addFollowerData(Telemetry telemetry, Follower follower) {
        Pose pose = follower.getPose();
        telemetry.addData("BAYGO", follower.getMode());
        telemetry.addData("x / y (in)", "%.2f / %.2f", pose.x, pose.y);
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading));
        if (follower.isBusy()) {
            telemetry.addData("path / t", "%d / %.3f", follower.getCurrentPathIndex(), follower.getCurrentT());
            telemetry.addData("remaining (in)", "%.1f", follower.getRemainingDistance());
        }
        telemetry.addData("position error (in)", "%.2f", follower.getTranslationalError().norm());
        telemetry.addData("heading error (deg)", "%.1f", Math.toDegrees(follower.getHeadingError()));
        double loopTime = follower.getLoopTime();
        telemetry.addData("loop", "%.1f ms (%.0f Hz)", loopTime * 1000, loopTime > 0 ? 1 / loopTime : 0);
        addWarnings(telemetry, follower);
    }

    /** Lines that only show when something is wrong: no start pose, odometry garbage, update() twice. */
    public static void addWarnings(Telemetry telemetry, Follower follower) {
        for (String warning : warnings(follower)) {
            telemetry.addLine(warning);
        }
    }

    /**
     * The same warnings as text (empty when all is well): no start pose, Pinpoint fault, odometry
     * garbage or jumps, slow loop, update() called twice.
     */
    public static List<String> warnings(Follower follower) {
        List<String> warnings = new ArrayList<>();
        if (!follower.isStartingPoseSet()) {
            warnings.add("WARNING: setStartingPose(...) was never called - the robot thinks it is at (0, 0)");
        }
        if (follower.getLocalizer() instanceof com.baymax.baygo.localization.PinpointLocalizer) {
            String status = String.valueOf(((com.baymax.baygo.localization.PinpointLocalizer) follower.getLocalizer()).getStatus());
            if (status.startsWith("FAULT")) {
                warnings.add("WARNING: Pinpoint " + status + " - check the pods and the I2C cable before the match");
            }
        }
        if (follower.isPoseLost()) {
            warnings.add("WARNING: odometry returns garbage - motors stopped (check the Pinpoint cable / ESD)");
        } else if (follower.getBadPoseCount() > 0) {
            warnings.add("odometry bad readings ignored: " + follower.getBadPoseCount());
        }
        if (follower.getRejectedJumpCount() > 0) {
            warnings.add("odometry jumps ignored: " + follower.getRejectedJumpCount()
                    + " (one-loop glitches; check the pods if this keeps growing)");
        }
        if (follower.getAverageLoopTime() > SLOW_LOOP) {
            warnings.add(String.format(Locale.US, "WARNING: slow loop %.0f ms (aim for under 25 ms: fewer sensor reads, no sleep())",
                    follower.getAverageLoopTime() * 1000));
        }
        if (follower.getDuplicateUpdateCount() > 0) {
            warnings.add("WARNING: follower.update() called twice in a loop " + follower.getDuplicateUpdateCount()
                    + " times (call it once)");
        }
        return warnings;
    }
}
