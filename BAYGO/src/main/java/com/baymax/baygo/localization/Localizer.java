package com.baymax.baygo.localization;

import com.baymax.baygo.geometry.Pose;

/** Tells the follower where the robot is. */
public interface Localizer {
    /** Reads the sensors. The follower calls this once per loop. */
    void update();

    /** Field pose in inches and radians. */
    Pose getPose();

    /** Tells the localizer where the robot is now, for example the start pose of an auto. */
    void setPose(Pose pose);

    /** Field-relative velocity: x and y in inches per second, heading in radians per second. */
    Pose getVelocity();
}
