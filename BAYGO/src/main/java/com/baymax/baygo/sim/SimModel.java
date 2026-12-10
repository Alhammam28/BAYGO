package com.baymax.baygo.sim;

import com.baymax.baygo.dashboard.Tune;
import com.baymax.baygo.follower.FollowerConstants;

/**
 * The simulated robot used by the Auto Planner, the Visualizer and the practice simulator. The
 * Auto-Tune Drive OpMode measures these on the real robot so the simulations match it.
 */
public class SimModel {
    /** The model every simulation uses unless told otherwise ("Simulator" group in Tuning). */
    public static final SimModel DEFAULT = new SimModel();

    @Tune(min = 0, max = 120, step = 1, help = "Top speed in/s (0 = use Follower maxVelocity)")
    public double topSpeed = 0;
    @Tune(min = 0.05, max = 1.5, step = 0.01, help = "Seconds to reach 63 % of top speed")
    public double responseTime = 0.35;
    @Tune(min = 0.3, max = 1, step = 0.01, help = "Sideways speed / forward speed")
    public double strafeEfficiency = 0.8;
    @Tune(min = 1, max = 12, step = 0.1, help = "Top turn rate, rad/s")
    public double topTurnRate = 4.5;
    @Tune(min = 0, max = 60, step = 1, help = "Rolling friction, in/s^2")
    public double friction = 15;

    public void applyTo(SimulatedMecanum robot, FollowerConstants follower) {
        robot.topSpeed = topSpeed > 0 ? topSpeed : Math.max(20, follower.maxVelocity);
        robot.responseTime = responseTime;
        robot.strafeEfficiency = strafeEfficiency;
        robot.topTurnRate = topTurnRate;
        robot.friction = friction;
    }
}
