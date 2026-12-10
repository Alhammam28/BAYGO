package com.baymax.baygo.vision;

import java.util.List;

/** Something that sees AprilTags, for example a webcam with the FTC AprilTag processor. */
public interface TagSource {
    /** This loop's detections (an empty list when nothing is seen). */
    List<TagObservation> latest();
}
