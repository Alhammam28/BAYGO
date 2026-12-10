package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.util.Clock;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Localizer for the goBILDA Pinpoint. The Pinpoint is reset to (0, 0, 0) when this is created;
 * {@link #setPose(Pose)} then maps its readings onto field coordinates in software, so setting a
 * start pose never races the Pinpoint's IMU calibration.
 */
public class PinpointLocalizer implements Localizer {
    private final GoBildaPinpointDriver pinpoint;
    private final Clock clock;
    private final VelocityEstimator velocityEstimator = new VelocityEstimator(0.3);

    private Pose devicePose = Pose.ZERO;
    private Pose pose = Pose.ZERO;
    private Pose velocity = Pose.ZERO;
    private final FieldTransform transform = new FieldTransform();
    private int badReads;

    public PinpointLocalizer(HardwareMap hardwareMap, PinpointConstants constants) {
        this(hardwareMap, constants, Clock.SYSTEM);
    }

    public PinpointLocalizer(HardwareMap hardwareMap, PinpointConstants constants, Clock clock) {
        this.clock = clock;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, constants.hardwareName);
        pinpoint.setOffsets(constants.forwardPodY, constants.strafePodX, DistanceUnit.INCH);
        if (constants.ticksPerInch > 0) {
            pinpoint.setEncoderResolution(constants.ticksPerInch, DistanceUnit.INCH);
        } else {
            pinpoint.setEncoderResolution(constants.podType);
        }
        pinpoint.setEncoderDirections(constants.forwardPodDirection, constants.strafePodDirection);
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void update() {
        pinpoint.update();
        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        double heading = pinpoint.getHeading(AngleUnit.RADIANS);
        if (Double.isNaN(x) || Double.isNaN(y) || Double.isNaN(heading)) {
            badReads++;
            return;
        }
        devicePose = new Pose(x, y, heading);
        pose = transform.toField(devicePose);
        velocity = velocityEstimator.update(pose, clock.seconds());
    }

    @Override
    public Pose getPose() {
        return pose;
    }

    @Override
    public void setPose(Pose fieldPose) {
        transform.align(devicePose, fieldPose);
        pose = fieldPose;
        velocity = Pose.ZERO;
        velocityEstimator.reset();
    }

    @Override
    public Pose getVelocity() {
        return velocity;
    }

    /** Pinpoint status for telemetry, for example READY or FAULT_NO_PODS_DETECTED. */
    public GoBildaPinpointDriver.DeviceStatus getStatus() {
        return pinpoint.getDeviceStatus();
    }

    /** Number of readings thrown away because the Pinpoint returned NaN. */
    public int getBadReadCount() {
        return badReads;
    }

    public GoBildaPinpointDriver getPinpoint() {
        return pinpoint;
    }
}
