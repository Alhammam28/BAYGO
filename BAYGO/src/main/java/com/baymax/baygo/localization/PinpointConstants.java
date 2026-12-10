package com.baymax.baygo.localization;

import com.baymax.baygo.dashboard.Tune;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

/**
 * Settings for the goBILDA Pinpoint odometry computer. Distances are inches, measured from the
 * robot's centre of rotation (the middle of the four drive wheels).
 */
public class PinpointConstants {
    /** Device name in the robot configuration. */
    @Tune(hidden = true)
    public String hardwareName = "pinpoint";
    /** Sideways position of the forward-measuring pod (Pinpoint X port). Left of centre is positive. */
    @Tune(live = false, help = "Forward pod: inches left of the centre of rotation")
    public double forwardPodY = 0;
    /** Forward position of the sideways-measuring pod (Pinpoint Y port). In front of centre is positive. */
    @Tune(live = false, help = "Strafe pod: inches in front of the centre of rotation")
    public double strafePodX = 0;
    @Tune(live = false)
    public GoBildaPinpointDriver.GoBildaOdometryPods podType =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    /** Set above zero to use custom pods instead of {@link #podType}. */
    @Tune(live = false)
    public double ticksPerInch = 0;
    @Tune(live = false)
    public GoBildaPinpointDriver.EncoderDirection forwardPodDirection =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    @Tune(live = false)
    public GoBildaPinpointDriver.EncoderDirection strafePodDirection =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    public PinpointConstants hardwareName(String name) {
        hardwareName = name;
        return this;
    }

    public PinpointConstants forwardPodY(double inches) {
        forwardPodY = inches;
        return this;
    }

    public PinpointConstants strafePodX(double inches) {
        strafePodX = inches;
        return this;
    }

    public PinpointConstants podType(GoBildaPinpointDriver.GoBildaOdometryPods type) {
        podType = type;
        return this;
    }

    public PinpointConstants ticksPerInch(double ticks) {
        ticksPerInch = ticks;
        return this;
    }

    public PinpointConstants encoderDirections(GoBildaPinpointDriver.EncoderDirection forwardPod,
                                               GoBildaPinpointDriver.EncoderDirection strafePod) {
        forwardPodDirection = forwardPod;
        strafePodDirection = strafePod;
        return this;
    }
}
