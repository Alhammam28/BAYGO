package com.baymax.baygo.vision;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.FieldShape;
import com.baymax.baygo.geometry.Pose;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * AprilTags for a BAYGO robot: corrects the pose and reads the HIVE state every loop. Give it a
 * {@link TagSource} (a webcam) and call {@link #update} with the current pose.
 */
public class TagVision {
    public final TagLayout layout;
    public final CameraMount camera;
    public final HiveStateDetector hive;
    public final TagRelocalizer relocalizer;
    private final TagSource source;
    private List<TagObservation> lastSeen = Collections.emptyList();

    public TagVision(TagSource source, TagLayout layout, CameraMount camera, TagRelocalizer.Settings settings) {
        this.source = source;
        this.layout = layout;
        this.camera = camera;
        this.hive = new HiveStateDetector(layout, camera);
        this.relocalizer = new TagRelocalizer(layout, camera, hive);
        if (settings != null) {
            settings.applyTo(relocalizer);
        }
    }

    /** Returns the corrected pose, or null when the pose should stay as it is. */
    public Pose update(Pose pose, double time) {
        return update(pose, time, true);
    }

    /**
     * Same, but with {@code allowCorrection} false only the HIVE state is read (for example while
     * the robot drives fast and the camera frame is already out of date).
     */
    public Pose update(Pose pose, double time, boolean allowCorrection) {
        List<TagObservation> tags = source == null ? Collections.<TagObservation>emptyList() : source.latest();
        lastSeen = tags == null ? Collections.<TagObservation>emptyList() : tags;
        hive.update(pose, lastSeen, time);
        Pose corrected = allowCorrection ? relocalizer.correct(pose, lastSeen, time) : null;
        publish(corrected == null ? pose : corrected);
        return corrected;
    }

    public List<TagObservation> getLastSeen() {
        return lastSeen;
    }

    private void publish(Pose pose) {
        BaygoDashboard.put("tags/seen", lastSeen.size());
        BaygoDashboard.put("tags/corrections", relocalizer.getCorrections());
        List<FieldShape> rays = new ArrayList<>();
        double cos = Math.cos(pose.heading);
        double sin = Math.sin(pose.heading);
        for (TagObservation tag : lastSeen) {
            double[] seen = camera.toRobot(tag.x, tag.y, tag.z);
            double x = pose.x + seen[0] * cos - seen[1] * sin;
            double y = pose.y + seen[0] * sin + seen[1] * cos;
            rays.add(FieldShape.line(pose.x, pose.y, x, y).stroke("#22d3ee").width(0.3).dashed());
            rays.add(FieldShape.circle(x, y, 1.2).fill("#22d3ee"));
        }
        BaygoDashboard.draw("tags", rays);
    }
}
