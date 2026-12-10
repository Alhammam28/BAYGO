package com.baymax.baygo.vision;

/** One AprilTag detection: its id and where it is from the camera (FTC ftcPose x, y, z, inches). */
public final class TagObservation {
    public final int id;
    public final double x;
    public final double y;
    public final double z;
    /** Detection confidence (FTC decisionMargin); bigger is better. */
    public final double margin;

    public TagObservation(int id, double x, double y, double z, double margin) {
        this.id = id;
        this.x = x;
        this.y = y;
        this.z = z;
        this.margin = margin;
    }

    public double range() {
        return Math.sqrt(x * x + y * y + z * z);
    }
}
