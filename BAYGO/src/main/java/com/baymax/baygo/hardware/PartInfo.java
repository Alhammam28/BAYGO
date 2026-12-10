package com.baymax.baygo.hardware;

import java.util.Map;

/**
 * A part of the robot that can say what hardware it is (motor, gearbox, servo) and what that
 * means for the mechanism (ticks per turn, top speed, torque). The dashboard's Hardware tab lists
 * the parts registered with BaygoDashboard.part(name, part).
 */
public interface PartInfo {
    /** Labelled values, for example "motor", "ticks per turn", "top speed". */
    Map<String, Object> partInfo();
}
