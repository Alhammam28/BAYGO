package com.baymax.baygo.tuning;

import com.baymax.baygo.drive.MecanumKinematics;
import com.baymax.baygo.drive.WheelPowered;
import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.localization.Localizer;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Finds drive wheels that spin the wrong way, automatically: each wheel alone gets a short push
 * forward and the odometry shows what the robot did. A left wheel pushing forward turns the robot
 * clockwise, a right wheel counter-clockwise, and both move it forward; a wheel that spins
 * backwards does the opposite. Needs the odometry working (Localization Test first) and about a
 * foot of floor around the robot.
 */
public final class DriveDirectionCheck {
    public enum Result {
        WAITING, OK, REVERSED, NO_MOVEMENT
    }

    public static final String[] WHEELS = {"frontLeft", "backLeft", "frontRight", "backRight"};

    public double power = 0.5;
    public double pulseSeconds = 0.4;
    public double restSeconds = 0.5;
    /** Forward movement (inches) that counts as "it moved". */
    public double minInches = 0.25;
    /** Turn (degrees) that counts as "it turned". */
    public double minDegrees = 1.5;

    private final Localizer localizer;
    private final WheelPowered drive;
    private final Result[] results = {Result.WAITING, Result.WAITING, Result.WAITING, Result.WAITING};
    private final double[] moved = new double[4];
    private final double[] turned = new double[4];
    private int index = -1;
    private boolean pulsing;
    private double phaseStart;
    private Pose start = Pose.ZERO;

    public DriveDirectionCheck(Localizer localizer, WheelPowered drive) {
        this.localizer = localizer;
        this.drive = drive;
    }

    public void start(double now) {
        index = 0;
        startPulse(now);
    }

    /** One step (it also updates the localizer); true when all four wheels were tested. */
    public boolean update(double now) {
        localizer.update();
        if (index < 0 || index >= 4) {
            drive.setWheelPowers(new double[4]);
            return true;
        }
        if (pulsing) {
            double[] powers = new double[4];
            powers[wheelIndex(index)] = power;
            drive.setWheelPowers(powers);
            if (now - phaseStart >= pulseSeconds) {
                Pose pose = localizer.getPose();
                Vector2d travel = pose.position().minus(start.position()).rotate(-start.heading);
                double turn = Math.toDegrees(MathUtil.angleDifference(pose.heading, start.heading));
                moved[index] = travel.x;
                turned[index] = turn;
                // Left wheels turn the robot clockwise (negative), right wheels counter-clockwise.
                double expectedTurn = index < 2 ? -1 : 1;
                if (Math.abs(turn) >= minDegrees) {
                    results[index] = Math.signum(turn) == expectedTurn ? Result.OK : Result.REVERSED;
                } else if (Math.abs(travel.x) >= minInches) {
                    results[index] = travel.x > 0 ? Result.OK : Result.REVERSED;
                } else {
                    results[index] = Result.NO_MOVEMENT;
                }
                pulsing = false;
                phaseStart = now;
                drive.setWheelPowers(new double[4]);
            }
            return false;
        }
        drive.setWheelPowers(new double[4]);
        if (now - phaseStart >= restSeconds) {
            index++;
            if (index >= 4) {
                return true;
            }
            startPulse(now);
        }
        return false;
    }

    public void cancel() {
        index = 4;
        drive.setWheelPowers(new double[4]);
    }

    private void startPulse(double now) {
        localizer.update();
        start = localizer.getPose();
        pulsing = true;
        phaseStart = now;
    }

    /** Index in setWheelPowers for wheel number {@code n} of {@link #WHEELS}. */
    private static int wheelIndex(int n) {
        switch (n) {
            case 0:
                return MecanumKinematics.FRONT_LEFT;
            case 1:
                return MecanumKinematics.BACK_LEFT;
            case 2:
                return MecanumKinematics.FRONT_RIGHT;
            default:
                return MecanumKinematics.BACK_RIGHT;
        }
    }

    public Result result(int wheel) {
        return results[wheel];
    }

    /** Names of the wheels that spin backwards ("frontLeft"...). */
    public List<String> reversedWheels() {
        List<String> names = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            if (results[i] == Result.REVERSED) {
                names.add(WHEELS[i]);
            }
        }
        return names;
    }

    public List<String> lines() {
        List<String> lines = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            String detail;
            switch (results[i]) {
                case OK:
                    detail = String.format(Locale.US, "OK (%+.1f in, %+.0f deg)", moved[i], turned[i]);
                    break;
                case REVERSED:
                    detail = String.format(Locale.US, "BACKWARDS (%+.1f in, %+.0f deg): flip %sDirection", moved[i], turned[i], WHEELS[i]);
                    break;
                case NO_MOVEMENT:
                    detail = "did not move the robot: more power, or check the wheel and the odometry";
                    break;
                default:
                    detail = i == index && pulsing ? "testing..." : "waiting";
                    break;
            }
            lines.add(WHEELS[i] + ": " + detail);
        }
        return lines;
    }
}
