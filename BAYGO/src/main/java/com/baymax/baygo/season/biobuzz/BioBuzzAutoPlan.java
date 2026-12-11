package com.baymax.baygo.season.biobuzz;

import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.paths.PathChain;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The BIOBUZZ autonomous routines as a list of steps. "BIOBUZZ Auto" runs these steps on the robot
 * and the dashboard's Auto Planner simulates the very same steps, so what you see in the planner
 * is what the robot does.
 */
public final class BioBuzzAutoPlan {
    public enum Routine {
        /** Alone: shoot, reload at the wall FLOWER, shoot the other CELL from the other half, PARK. */
        FULL,
        /** With a SUPPORT partner, from CELL_SIDE: shoot, reload, come back, shoot again after the partner's TIP. */
        CYCLE,
        /** With a CYCLE partner, from OTHER_SIDE: load at the far FLOWER, shoot after the first TIP, PARK. */
        SUPPORT,
        SHOOT_AND_PARK,
        PARK_ONLY
    }

    public static final class Step {
        public enum Kind {
            /** Start the flywheel (the turret always aims). */
            SPIN_UP,
            SPIN_DOWN,
            INTAKE_ON,
            INTAKE_OFF,
            /** Follow {@link #path}. */
            DRIVE,
            /** Wait for the shooter (at most readyTimeout), feed for feedSeconds, then count a TIP. */
            SHOOT,
            /** Wait {@link #seconds} with the intake running. */
            PICKUP,
            /** Wait until {@link #seconds} into AUTO. */
            WAIT_UNTIL,
            /** The partner's TIP: the other CELL is up now. */
            HIVE_TIPPED,
            /** Wait {@link #seconds} doing nothing. */
            WAIT
        }

        public final Kind kind;
        public final String label;
        public final PathChain path;
        public final double seconds;

        Step(Kind kind, String label, PathChain path, double seconds) {
            this.kind = kind;
            this.label = label;
            // The step's label names its path, so the test log and precision report show "to shot 1".
            this.path = path != null && path.getName().isEmpty() && label != null ? path.named(label) : path;
            this.seconds = seconds;
        }

        /** True for steps that take time (shown on the planner timeline). */
        public boolean isTimed() {
            return kind == Kind.DRIVE || kind == Kind.SHOOT || kind == Kind.PICKUP || kind == Kind.WAIT_UNTIL || kind == Kind.WAIT;
        }

        /** Follow a path (autos drawn in the Visualizer build their steps with these). */
        public static Step drive(String label, PathChain path) {
            return new Step(Kind.DRIVE, label, path, 0);
        }

        /** Wait for the shooter, feed, then count a TIP. */
        public static Step shoot(String label) {
            return new Step(Kind.SHOOT, label, null, 0);
        }

        /** Wait with the intake running. */
        public static Step pickup(String label, double seconds) {
            return new Step(Kind.PICKUP, label, null, seconds);
        }

        public static Step waitSeconds(String label, double seconds) {
            return new Step(Kind.WAIT, label, null, seconds);
        }

        /** Wait until this many seconds into AUTO. */
        public static Step waitUntil(String label, double autoSeconds) {
            return new Step(Kind.WAIT_UNTIL, label, null, autoSeconds);
        }

        /** SPIN_UP, SPIN_DOWN, INTAKE_ON, INTAKE_OFF or HIVE_TIPPED. */
        public static Step instant(Kind kind, String label) {
            return new Step(kind, label, null, 0);
        }
    }

    private BioBuzzAutoPlan() {
    }

    /** The steps of a routine from a start position. */
    public static List<Step> steps(Routine routine, BioBuzzPaths paths, StartPosition start, AutoTiming timing) {
        List<Step> steps = new ArrayList<>();
        switch (routine) {
            case PARK_ONLY:
                drive(steps, "LEAVE and PARK", paths.startToPark(start));
                break;
            case CYCLE:
                add(steps, Step.Kind.SPIN_UP, "flywheel on");
                drive(steps, "to shot 1", paths.startToFirstShot(start));
                shoot(steps, "volley 1");
                add(steps, Step.Kind.INTAKE_ON, "intake on");
                drive(steps, "to wall FLOWER", paths.firstShotToWallFlower());
                steps.add(new Step(Step.Kind.PICKUP, "pick up POLLEN", null, timing.pickupSeconds));
                drive(steps, "back to shot 1", paths.wallFlowerToFirstShot());
                add(steps, Step.Kind.INTAKE_OFF, "intake off");
                steps.add(new Step(Step.Kind.WAIT_UNTIL, "wait for partner TIP", null, timing.partnerRaisesCellTime));
                add(steps, Step.Kind.HIVE_TIPPED, "partner TIP: our CELL is up again");
                shoot(steps, "volley 2");
                add(steps, Step.Kind.SPIN_DOWN, "flywheel off");
                drive(steps, "PARK (HIVE-side slot)", paths.firstShotToParkHiveSlot());
                break;
            case SUPPORT:
                add(steps, Step.Kind.INTAKE_ON, "intake on");
                drive(steps, "to far FLOWER", paths.startToFarFlower(start));
                steps.add(new Step(Step.Kind.PICKUP, "pick up POLLEN", null, timing.pickupSeconds));
                add(steps, Step.Kind.INTAKE_OFF, "intake off");
                add(steps, Step.Kind.SPIN_UP, "flywheel on");
                steps.add(new Step(Step.Kind.WAIT_UNTIL, "wait for the first TIP", null, timing.partnerTipTime));
                add(steps, Step.Kind.HIVE_TIPPED, "first TIP: this CELL is up");
                shoot(steps, "volley from the FLOWER");
                add(steps, Step.Kind.SPIN_DOWN, "flywheel off");
                drive(steps, "PARK (corner slot)", paths.farFlowerToPark());
                break;
            case SHOOT_AND_PARK:
                add(steps, Step.Kind.SPIN_UP, "flywheel on");
                drive(steps, "to shot 1", paths.startToFirstShot(start));
                shoot(steps, "volley");
                add(steps, Step.Kind.SPIN_DOWN, "flywheel off");
                drive(steps, "PARK", paths.firstShotToPark());
                break;
            default:
                add(steps, Step.Kind.SPIN_UP, "flywheel on");
                drive(steps, "to shot 1", paths.startToFirstShot(start));
                shoot(steps, "volley 1");
                add(steps, Step.Kind.INTAKE_ON, "intake on");
                drive(steps, "to wall FLOWER", paths.firstShotToWallFlower());
                steps.add(new Step(Step.Kind.PICKUP, "pick up POLLEN", null, timing.pickupSeconds));
                drive(steps, "to shot 2 (other half)", paths.wallFlowerToSecondShot());
                add(steps, Step.Kind.INTAKE_OFF, "intake off");
                shoot(steps, "volley 2");
                add(steps, Step.Kind.SPIN_DOWN, "flywheel off");
                drive(steps, "PARK", paths.secondShotToPark());
                break;
        }
        return Collections.unmodifiableList(steps);
    }

    /** Where a routine parks (also used when the park safety takes over). */
    public static Pose parkPose(Routine routine, BioBuzzPaths paths) {
        switch (routine) {
            case CYCLE:
                return paths.parkHiveSlot();
            case SUPPORT:
                return paths.parkCornerSlot();
            default:
                return paths.park();
        }
    }

    /** The usual partner start for a start position (the other side of your alliance area). */
    public static StartPosition partnerStart(StartPosition start) {
        return start == StartPosition.OTHER_SIDE ? StartPosition.CELL_SIDE : StartPosition.OTHER_SIDE;
    }

    private static void add(List<Step> steps, Step.Kind kind, String label) {
        steps.add(new Step(kind, label, null, 0));
    }

    private static void drive(List<Step> steps, String label, PathChain path) {
        steps.add(new Step(Step.Kind.DRIVE, label, path, 0));
    }

    private static void shoot(List<Step> steps, String label) {
        steps.add(new Step(Step.Kind.SHOOT, label, null, 0));
    }
}
