package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.util.Clock;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Localizer for two dead-wheel pods plus the hub IMU, which gives the heading. */
public class TwoWheelLocalizer implements Localizer {
    private final DcMotorEx forward;
    private final DcMotorEx strafe;
    private final IMU imu;
    private final TwoWheelConstants constants;
    private final Clock clock;
    private final VelocityEstimator velocityEstimator = new VelocityEstimator(0.3);
    private int lastForward;
    private int lastStrafe;
    private double lastImuHeading;
    private double headingOffset;
    private boolean hasLast;
    private Pose pose = Pose.ZERO;
    private Pose velocity = Pose.ZERO;

    public TwoWheelLocalizer(HardwareMap hardwareMap, TwoWheelConstants constants) {
        this(hardwareMap, constants, Clock.SYSTEM);
    }

    public TwoWheelLocalizer(HardwareMap hardwareMap, TwoWheelConstants constants, Clock clock) {
        this.constants = constants;
        this.clock = clock;
        forward = hardwareMap.get(DcMotorEx.class, constants.forwardEncoder);
        strafe = hardwareMap.get(DcMotorEx.class, constants.strafeEncoder);
        imu = hardwareMap.get(IMU.class, constants.imuName);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(constants.logoDirection, constants.usbDirection)));
        imu.resetYaw();
        lastImuHeading = readImu();
    }

    private double readImu() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        int forwardTicks = forward.getCurrentPosition();
        int strafeTicks = strafe.getCurrentPosition();
        double imuHeading = readImu();
        if (hasLast) {
            double turn = MathUtil.angleDifference(imuHeading, lastImuHeading);
            double[] step = Odometry.twoWheelStep(
                    (forwardTicks - lastForward) * constants.forwardDirection * constants.inchesPerTick,
                    (strafeTicks - lastStrafe) * constants.strafeDirection * constants.inchesPerTick,
                    turn, constants.forwardPodY, constants.strafePodX);
            pose = Odometry.integrate(pose, step[0], step[1], turn);
        }
        pose = pose.withHeading(MathUtil.normalizeAngle(imuHeading + headingOffset));
        lastForward = forwardTicks;
        lastStrafe = strafeTicks;
        lastImuHeading = imuHeading;
        hasLast = true;
        velocity = velocityEstimator.update(pose, clock.seconds());
    }

    @Override
    public Pose getPose() {
        return pose;
    }

    @Override
    public void setPose(Pose newPose) {
        headingOffset = MathUtil.angleDifference(newPose.heading, lastImuHeading);
        pose = newPose;
        velocity = Pose.ZERO;
        velocityEstimator.reset();
    }

    @Override
    public Pose getVelocity() {
        return velocity;
    }
}
