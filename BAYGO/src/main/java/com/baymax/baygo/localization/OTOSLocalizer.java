package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.util.Clock;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Localizer for the SparkFun OTOS. Keep the robot still while it is created (IMU calibration). */
public class OTOSLocalizer implements Localizer {
    private final SparkFunOTOS otos;
    private final Clock clock;
    private final FieldTransform transform = new FieldTransform();
    private final VelocityEstimator velocityEstimator = new VelocityEstimator(0.3);
    private Pose devicePose = Pose.ZERO;
    private Pose pose = Pose.ZERO;
    private Pose velocity = Pose.ZERO;

    public OTOSLocalizer(HardwareMap hardwareMap, OTOSConstants constants) {
        this(hardwareMap, constants, Clock.SYSTEM);
    }

    public OTOSLocalizer(HardwareMap hardwareMap, OTOSConstants constants, Clock clock) {
        this.clock = clock;
        otos = hardwareMap.get(SparkFunOTOS.class, constants.hardwareName);
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.RADIANS);
        otos.setOffset(new SparkFunOTOS.Pose2D(constants.offsetX, constants.offsetY, constants.offsetHeading));
        otos.setLinearScalar(constants.linearScalar);
        otos.setAngularScalar(constants.angularScalar);
        otos.calibrateImu();
        otos.resetTracking();
    }

    @Override
    public void update() {
        SparkFunOTOS.Pose2D reading = otos.getPosition();
        devicePose = new Pose(reading.x, reading.y, reading.h);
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

    public SparkFunOTOS getOtos() {
        return otos;
    }
}
