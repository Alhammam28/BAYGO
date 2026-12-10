package com.baymax.baygo.localization;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/** One forward pod, one sideways pod and the hub IMU for heading. Inches from the centre of rotation. */
public class TwoWheelConstants {
    public String forwardEncoder = "forwardEncoder";
    public String strafeEncoder = "strafeEncoder";
    public double inchesPerTick = 1.0 / (19.89436789 * 25.4);
    public double forwardPodY = 3.86;
    public double strafePodX = -3.92;
    public double forwardDirection = 1;
    public double strafeDirection = 1;
    public String imuName = "imu";
    public RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    public TwoWheelConstants encoders(String forward, String strafe) {
        forwardEncoder = forward;
        strafeEncoder = strafe;
        return this;
    }

    public TwoWheelConstants podPositions(double forwardY, double strafeX) {
        forwardPodY = forwardY;
        strafePodX = strafeX;
        return this;
    }

    public TwoWheelConstants directions(double forward, double strafe) {
        forwardDirection = forward;
        strafeDirection = strafe;
        return this;
    }

    public TwoWheelConstants hubOrientation(RevHubOrientationOnRobot.LogoFacingDirection logo,
                                            RevHubOrientationOnRobot.UsbFacingDirection usb) {
        logoDirection = logo;
        usbDirection = usb;
        return this;
    }
}
