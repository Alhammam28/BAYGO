package com.baymax.baygo.baymax;

import com.baymax.baygo.dashboard.Tune;

/**
 * How the robot drives with the KARATE chip in (BaygoRobot TeleOp, DriverControls.karate). Made for
 * defense and for holding your ground: a straight stick (more push at half stick), full-speed
 * turning, and the stance: let go of the sticks and the robot plants itself where it stopped and
 * pushes back when shoved, until a stick moves again.
 */
public class KarateChip {
    @Tune(min = 0.5, max = 3, step = 0.1, help = "KARATE stick curve: 1 = straight (more push at half stick), 2 = like HEALTHCARE")
    public double stickCurve = 1.0;
    @Tune(min = 0.1, max = 1, step = 0.05, help = "KARATE turn speed (1 = full)")
    public double turnSpeed = 1.0;
    @Tune(help = "KARATE stance: let go of the sticks and the robot plants itself and pushes back when shoved; a stick moves it again")
    public boolean stance = true;
    @Tune(min = 0, max = 1, step = 0.05, help = "Sticks let go this long before the stance (s)")
    public double stanceDelay = 0.25;
    @Tune(min = 0, max = 30, step = 1, help = "The stance starts only below this speed (in/s)")
    public double stanceSpeed = 8;
}
