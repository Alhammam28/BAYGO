package com.baymax.baygo.paths;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Named things to do while driving, for paths with markers from the Visualizer:
 * {@code new Markers().on("INTAKE_ON", () -> shooter.intake(1))}, then
 * {@code .atT(0.4, markers.get("INTAKE_ON"))} in the path.
 */
public final class Markers {
    private final Map<String, Runnable> actions = new LinkedHashMap<>();

    public Markers on(String name, Runnable action) {
        actions.put(name, action);
        return this;
    }

    /** The action for a name; a name nobody registered does nothing. */
    public Runnable get(final String name) {
        Runnable action = actions.get(name);
        return action != null ? action : new Runnable() {
            @Override
            public void run() {
                // no action registered for this marker
            }
        };
    }

    public boolean has(String name) {
        return actions.containsKey(name);
    }
}
