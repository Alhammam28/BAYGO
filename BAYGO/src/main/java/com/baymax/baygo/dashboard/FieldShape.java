package com.baymax.baygo.dashboard;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.PathChain;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Something to draw on the dashboard field, in field inches (x to the right, y up, like the
 * BAYGO field coordinates). Build it with a factory, then style it:
 * {@code FieldShape.circle(72, 72, 3).fill("#F2C230")}.
 */
public final class FieldShape {
    private static final int SAMPLES_PER_PATH = 24;

    final Map<String, Object> data = new LinkedHashMap<>();

    private FieldShape(String type) {
        data.put("t", type);
    }

    public static FieldShape rect(double x, double y, double width, double height) {
        FieldShape shape = new FieldShape("rect");
        shape.data.put("x", x);
        shape.data.put("y", y);
        shape.data.put("w", width);
        shape.data.put("h", height);
        return shape;
    }

    public static FieldShape line(double x1, double y1, double x2, double y2) {
        FieldShape shape = new FieldShape("line");
        shape.data.put("pts", new double[] {x1, y1, x2, y2});
        return shape;
    }

    public static FieldShape line(Vector2d from, Vector2d to) {
        return line(from.x, from.y, to.x, to.y);
    }

    public static FieldShape circle(double x, double y, double radius) {
        FieldShape shape = new FieldShape("circle");
        shape.data.put("x", x);
        shape.data.put("y", y);
        shape.data.put("r", radius);
        return shape;
    }

    /** Closed shape through x1, y1, x2, y2, ... */
    public static FieldShape polygon(double... xy) {
        FieldShape shape = new FieldShape("poly");
        shape.data.put("pts", xy.clone());
        return shape;
    }

    /** Open line through the points. */
    public static FieldShape polyline(List<Vector2d> points) {
        double[] xy = new double[points.size() * 2];
        for (int i = 0; i < points.size(); i++) {
            xy[2 * i] = round(points.get(i).x);
            xy[2 * i + 1] = round(points.get(i).y);
        }
        FieldShape shape = new FieldShape("path");
        shape.data.put("pts", xy);
        return shape;
    }

    /** Every path of a chain, sampled into one line. */
    public static FieldShape path(PathChain chain) {
        List<Vector2d> points = new ArrayList<>();
        for (int index = 0; index < chain.size(); index++) {
            for (int sample = index == 0 ? 0 : 1; sample <= SAMPLES_PER_PATH; sample++) {
                points.add(chain.getPath(index).getCurve().point(sample / (double) SAMPLES_PER_PATH));
            }
        }
        return polyline(points);
    }

    /** Robot square (size in inches) with a line showing where its front points. */
    public static FieldShape robot(Pose pose, double size) {
        FieldShape shape = new FieldShape("robot");
        shape.data.put("x", round(pose.x));
        shape.data.put("y", round(pose.y));
        shape.data.put("h", Math.round(pose.heading * 1000) / 1000.0);
        shape.data.put("s", size);
        return shape;
    }

    /**
     * A picture laid on the field, for example the season's top-down field map. It covers
     * x..x+width and y..y+height in field inches. src is a dashboard address such as
     * "/fields/biobuzz.webp" (files in the library's dashboard/web/fields folder).
     */
    public static FieldShape image(String src, double x, double y, double width, double height) {
        FieldShape shape = new FieldShape("image");
        shape.data.put("src", src);
        shape.data.put("x", x);
        shape.data.put("y", y);
        shape.data.put("w", width);
        shape.data.put("h", height);
        return shape;
    }

    public static FieldShape text(double x, double y, String text) {
        FieldShape shape = new FieldShape("text");
        shape.data.put("x", x);
        shape.data.put("y", y);
        shape.data.put("text", text);
        return shape;
    }

    // ---------------------------------------------------------------- style

    public FieldShape fill(String color) {
        data.put("fill", color);
        return this;
    }

    public FieldShape stroke(String color) {
        data.put("stroke", color);
        return this;
    }

    public FieldShape width(double lineWidth) {
        data.put("lw", lineWidth);
        return this;
    }

    public FieldShape dashed() {
        data.put("dash", true);
        return this;
    }

    public FieldShape alpha(double opacity) {
        data.put("alpha", opacity);
        return this;
    }

    /** Text size in inches. */
    public FieldShape size(double inches) {
        data.put("size", inches);
        return this;
    }

    public FieldShape label(String text) {
        data.put("label", text);
        return this;
    }

    private static double round(double value) {
        return Math.round(value * 100) / 100.0;
    }
}
