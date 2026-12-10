package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.dashboard.Tune;

/** BIOBUZZ Auto timing, all in seconds. Tunable from the dashboard ("Auto" group). */
public class AutoTiming {
    @Tune(help = "Time kept back to drive into the LOADING ZONE", min = 1, max = 10, step = 0.5)
    public double parkReserve = 4.0;
    @Tune(help = "How long the kicker runs to empty the robot", min = 0.2, max = 4, step = 0.1)
    public double feedSeconds = 1.6;
    @Tune(help = "Time to pull POLLEN out of a FLOWER", min = 0, max = 3, step = 0.1)
    public double pickupSeconds = 0.8;
    @Tune(help = "Longest wait for the flywheel and turret before feeding anyway", min = 0, max = 3, step = 0.1)
    public double readyTimeout = 1.5;
    @Tune(help = "SUPPORT: when the partner's first TIP is expected (agree with your partner)", min = 0, max = 25, step = 0.5)
    public double partnerTipTime = 8.0;
    @Tune(help = "CYCLE: when the SUPPORT partner's TIP raises our CELL again", min = 0, max = 25, step = 0.5)
    public double partnerRaisesCellTime = 12.0;
    @Tune(help = "Auto Planner only: how long the shooter takes to be ready before a volley", min = 0, max = 3, step = 0.1)
    public double plannerReadySeconds = 1.0;
}
