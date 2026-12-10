package org.firstinspires.ftc.teamcode.baygo;

import com.baymax.baygo.vision.TagLayout;
import com.baymax.baygo.vision.TagObservation;
import com.baymax.baygo.vision.TagSource;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * A webcam that sees the BIOBUZZ CELL tags (ids 30 to 45, 3.25 in). The SDK's BIOBUZZ library
 * describes them as clusters that move with the HIVE, so BAYGO asks for every tag on its own and
 * works out the field geometry itself ({@link com.baymax.baygo.vision.TagVision}).
 */
public final class TagCamera implements TagSource {
    /** Name of the webcam in the robot configuration. */
    public static final String DEFAULT_NAME = "Webcam 1";
    /** Printed tag size (black square), inches. */
    public static final double TAG_SIZE = 3.25;

    private final VisionPortal portal;
    private final AprilTagProcessor processor;

    private TagCamera(VisionPortal portal, AprilTagProcessor processor) {
        this.portal = portal;
        this.processor = processor;
    }

    /** The webcam with the BIOBUZZ tags, or null when the robot configuration has no such webcam. */
    public static TagCamera create(HardwareMap hardwareMap, String webcamName) {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, webcamName);
        if (webcam == null) {
            return null;
        }
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
        for (TagLayout.Cell cell : TagLayout.Cell.values()) {
            for (int id : cell.ids) {
                library.addTag(id, "BIOBUZZ " + cell.name() + " " + id, TAG_SIZE, DistanceUnit.INCH);
            }
        }
        AprilTagProcessor processor = new AprilTagProcessor.Builder()
                .setTagLibrary(library.build())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.RADIANS)
                .build();
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(processor)
                .build();
        return new TagCamera(portal, processor);
    }

    /** Tags in the newest camera frame (empty when no new frame arrived since the last call). */
    @Override
    public List<TagObservation> latest() {
        List<AprilTagDetection> detections = processor.getFreshDetections();
        if (detections == null || detections.isEmpty()) {
            return Collections.emptyList();
        }
        List<TagObservation> seen = new ArrayList<>();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection && detection.ftcPose != null) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                seen.add(new TagObservation(tag.id, tag.ftcPose.x, tag.ftcPose.y, tag.ftcPose.z, tag.decisionMargin));
            }
        }
        return seen;
    }

    /** Frames per second the camera delivers. */
    public float getFps() {
        return portal.getFps();
    }

    public VisionPortal.CameraState getState() {
        return portal.getCameraState();
    }

    public void close() {
        portal.close();
    }
}
