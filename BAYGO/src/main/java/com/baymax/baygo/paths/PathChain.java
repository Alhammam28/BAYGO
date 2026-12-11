package com.baymax.baygo.paths;

import com.baymax.baygo.geometry.Pose;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Paths driven one after another without stopping in between. The follower only slows down
 * before corners that are too sharp to take at speed, and at the very end.
 */
public class PathChain {
    private final List<Path> paths;
    private final List<PathCallback> callbacks;
    private final double[] lengthAfter;
    private String name = "";

    public PathChain(List<Path> paths, List<PathCallback> callbacks) {
        if (paths.isEmpty()) {
            throw new IllegalArgumentException("A PathChain needs at least one path");
        }
        this.paths = Collections.unmodifiableList(new ArrayList<>(paths));
        this.callbacks = Collections.unmodifiableList(new ArrayList<>(callbacks));
        lengthAfter = new double[paths.size()];
        for (int i = paths.size() - 2; i >= 0; i--) {
            lengthAfter[i] = lengthAfter[i + 1] + paths.get(i + 1).length();
        }
    }

    public static PathChain of(Path... paths) {
        return new PathChain(Arrays.asList(paths), Collections.<PathCallback>emptyList());
    }

    public int size() {
        return paths.size();
    }

    public Path getPath(int index) {
        return paths.get(index);
    }

    public List<PathCallback> getCallbacks() {
        return callbacks;
    }

    /** Total length of the paths after {@code index}, in inches. */
    public double lengthAfter(int index) {
        return lengthAfter[index];
    }

    public double length() {
        return paths.get(0).length() + lengthAfter[0];
    }

    public Pose getEndPose() {
        return paths.get(paths.size() - 1).getEndPose();
    }

    /**
     * Names the chain, for example "first shot": the dashboard's test log and precision report
     * then show it by name and compare it with the same chain in earlier runs.
     */
    public PathChain named(String chainName) {
        name = chainName == null ? "" : chainName.trim();
        return this;
    }

    /** The chain's name, or "" when it has none. */
    public String getName() {
        return name;
    }
}
