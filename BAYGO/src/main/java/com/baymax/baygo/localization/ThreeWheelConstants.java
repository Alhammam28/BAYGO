package com.baymax.baygo.localization;

/**
 * Three dead-wheel pods read by the hubs: two parallel (forward) pods and one sideways pod.
 * Distances are inches from the robot's centre of rotation. Defaults match the BAYMAX R2 CAD
 * ("78W" odometry, 160 mm track) with goBILDA 4-bar pods.
 */
public class ThreeWheelConstants {
    /** Names of the motor ports the pod encoders are plugged into. */
    public String leftEncoder = "leftEncoder";
    public String rightEncoder = "rightEncoder";
    public String strafeEncoder = "strafeEncoder";
    /** goBILDA 4-bar pod: 19.894 ticks per mm. */
    public double inchesPerTick = 1.0 / (19.89436789 * 25.4);
    public double leftPodY = 3.86;
    public double rightPodY = -2.44;
    public double strafePodX = -3.92;
    /** 1 or -1 to flip a pod that counts backwards. */
    public double leftDirection = 1;
    public double rightDirection = 1;
    public double strafeDirection = 1;

    public ThreeWheelConstants encoders(String left, String right, String strafe) {
        leftEncoder = left;
        rightEncoder = right;
        strafeEncoder = strafe;
        return this;
    }

    public ThreeWheelConstants podPositions(double leftY, double rightY, double strafeX) {
        leftPodY = leftY;
        rightPodY = rightY;
        strafePodX = strafeX;
        return this;
    }

    public ThreeWheelConstants directions(double left, double right, double strafe) {
        leftDirection = left;
        rightDirection = right;
        strafeDirection = strafe;
        return this;
    }

    public ThreeWheelConstants inchesPerTick(double inches) {
        inchesPerTick = inches;
        return this;
    }
}
