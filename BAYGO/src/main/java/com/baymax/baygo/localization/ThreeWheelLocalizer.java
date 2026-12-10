package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.util.Clock;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Localizer for three dead-wheel pods plugged into hub encoder ports. */
public class ThreeWheelLocalizer implements Localizer {
    private final DcMotorEx left;
    private final DcMotorEx right;
    private final DcMotorEx strafe;
    private final ThreeWheelConstants constants;
    private final Clock clock;
    private final VelocityEstimator velocityEstimator = new VelocityEstimator(0.3);
    private int lastLeft;
    private int lastRight;
    private int lastStrafe;
    private boolean hasLast;
    private Pose pose = Pose.ZERO;
    private Pose velocity = Pose.ZERO;

    public ThreeWheelLocalizer(HardwareMap hardwareMap, ThreeWheelConstants constants) {
        this(hardwareMap, constants, Clock.SYSTEM);
    }

    public ThreeWheelLocalizer(HardwareMap hardwareMap, ThreeWheelConstants constants, Clock clock) {
        this.constants = constants;
        this.clock = clock;
        left = hardwareMap.get(DcMotorEx.class, constants.leftEncoder);
        right = hardwareMap.get(DcMotorEx.class, constants.rightEncoder);
        strafe = hardwareMap.get(DcMotorEx.class, constants.strafeEncoder);
    }

    @Override
    public void update() {
        int leftTicks = left.getCurrentPosition();
        int rightTicks = right.getCurrentPosition();
        int strafeTicks = strafe.getCurrentPosition();
        if (hasLast) {
            double[] step = Odometry.threeWheelStep(
                    (leftTicks - lastLeft) * constants.leftDirection * constants.inchesPerTick,
                    (rightTicks - lastRight) * constants.rightDirection * constants.inchesPerTick,
                    (strafeTicks - lastStrafe) * constants.strafeDirection * constants.inchesPerTick,
                    constants.leftPodY, constants.rightPodY, constants.strafePodX);
            pose = Odometry.integrate(pose, step[0], step[1], step[2]);
        }
        lastLeft = leftTicks;
        lastRight = rightTicks;
        lastStrafe = strafeTicks;
        hasLast = true;
        velocity = velocityEstimator.update(pose, clock.seconds());
    }

    @Override
    public Pose getPose() {
        return pose;
    }

    @Override
    public void setPose(Pose newPose) {
        pose = newPose;
        velocity = Pose.ZERO;
        velocityEstimator.reset();
    }

    @Override
    public Pose getVelocity() {
        return velocity;
    }
}
