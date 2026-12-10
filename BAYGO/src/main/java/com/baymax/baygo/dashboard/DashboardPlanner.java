package com.baymax.baygo.dashboard;

import java.util.List;
import java.util.Map;

/**
 * The dashboard's "Auto Planner" tab: a season plugs in its autonomous routines here
 * (see BioBuzzPlanner). Choices travel as text, the plan as JSON.
 */
public interface DashboardPlanner {
    /** Every choice and its possible values, for example "routine" -> [FULL, CYCLE, ...]. */
    Map<String, List<String>> options();

    /** Value used for each choice when the page opens. */
    Map<String, String> defaults();

    /** Simulates the chosen routines and returns the plan as JSON. */
    String plan(Map<String, String> choices);

    /**
     * Moves a draggable spot to (x, y) in field inches, as drawn for these choices.
     * Returns true when a setting changed.
     */
    boolean moveSpot(String spot, double x, double y, Map<String, String> choices);
}
