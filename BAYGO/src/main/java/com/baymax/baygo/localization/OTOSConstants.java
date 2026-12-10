package com.baymax.baygo.localization;

/** SparkFun Optical Tracking Odometry Sensor settings. Inches and radians. */
public class OTOSConstants {
    public String hardwareName = "sensor_otos";
    /** Sensor position on the robot: forward, left (inches) and rotation (radians). */
    public double offsetX = 0;
    public double offsetY = 0;
    public double offsetHeading = 0;
    /** Calibration multipliers (1.0 = none); see the SparkFun OTOS guide. */
    public double linearScalar = 1.0;
    public double angularScalar = 1.0;

    public OTOSConstants hardwareName(String name) {
        hardwareName = name;
        return this;
    }

    public OTOSConstants offset(double forward, double left, double headingRadians) {
        offsetX = forward;
        offsetY = left;
        offsetHeading = headingRadians;
        return this;
    }

    public OTOSConstants scalars(double linear, double angular) {
        linearScalar = linear;
        angularScalar = angular;
        return this;
    }
}
