package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

/** Maps a sensor's own coordinates (zero where it was reset) onto field coordinates. */
public final class FieldTransform {
    private double rotation;
    private Vector2d translation = Vector2d.ZERO;

    /** From now on, {@code devicePose} corresponds to {@code fieldPose}. */
    public void align(Pose devicePose, Pose fieldPose) {
        rotation = MathUtil.angleDifference(fieldPose.heading, devicePose.heading);
        translation = fieldPose.position().minus(devicePose.position().rotate(rotation));
    }

    public Pose toField(Pose devicePose) {
        Vector2d position = devicePose.position().rotate(rotation).plus(translation);
        return new Pose(position.x, position.y, MathUtil.normalizeAngle(devicePose.heading + rotation));
    }
}
