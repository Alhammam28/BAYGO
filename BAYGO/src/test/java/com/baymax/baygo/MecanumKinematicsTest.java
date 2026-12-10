package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.drive.MecanumKinematics;
import com.baymax.baygo.geometry.Vector2d;

import org.junit.Test;

public class MecanumKinematicsTest {
    private static final double EPS = 1e-6;

    @Test
    public void mixAndEffortAreInverse() {
        double[] effort = MecanumKinematics.robotEffort(MecanumKinematics.mix(0.3, -0.2, 0.1));
        assertEquals(0.3, effort[0], EPS);
        assertEquals(-0.2, effort[1], EPS);
        assertEquals(0.1, effort[2], EPS);
    }

    @Test
    public void followerServesTurnThenCorrectionThenDrive() {
        double[] wheels = MecanumKinematics.followerPowers(new Vector2d(0, 0.3), new Vector2d(1, 0), 0.4, 1.0, 1.0);
        assertTrue(maxAbs(wheels) <= 1 + EPS);
        double[] effort = MecanumKinematics.robotEffort(wheels);
        assertEquals(0.4, effort[2], EPS);
        assertEquals(0.3, effort[1], EPS);
        assertEquals(0.3, effort[0], 1e-4);
    }

    @Test
    public void oversizedCorrectionIsScaledToTheBudget() {
        double[] wheels = MecanumKinematics.followerPowers(new Vector2d(2, 0), new Vector2d(1, 0), 0, 0.5, 1.0);
        for (double wheel : wheels) {
            assertEquals(0.5, wheel, EPS);
        }
    }

    @Test
    public void teleOpScalesEverythingTogether() {
        double[] wheels = MecanumKinematics.teleOpPowers(new Vector2d(1, 0), 1, 1, 1);
        double[] effort = MecanumKinematics.robotEffort(wheels);
        assertEquals(0.5, effort[0], EPS);
        assertEquals(0.5, effort[2], EPS);
        assertEquals(1.0, maxAbs(wheels), EPS);
    }

    private static double maxAbs(double[] values) {
        double max = 0;
        for (double value : values) {
            max = Math.max(max, Math.abs(value));
        }
        return max;
    }
}
