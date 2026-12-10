package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.season.biobuzz.BioBuzz;
import com.baymax.baygo.season.biobuzz.BioBuzzPaths;
import com.baymax.baygo.season.biobuzz.Hive;
import com.baymax.baygo.season.biobuzz.HiveAiming;
import com.baymax.baygo.season.biobuzz.TargetSelector;
import com.baymax.baygo.shooting.ShotSolver;
import com.baymax.baygo.season.biobuzz.StartPosition;
import com.baymax.baygo.shooting.FieldTarget;
import com.baymax.baygo.util.Alliance;

import org.junit.Test;

import java.util.Arrays;
import java.util.List;

/** Checks the BIOBUZZ field model against the Competition Manual. */
public class BioBuzzTest {
    private static final double EPS = 1e-6;

    @Test
    public void aimPointMatchesTheManualHeights() {
        assertEquals(58.3, BioBuzz.CELL_AIM_HEIGHT, 0.05);
        assertEquals(16.5, BioBuzz.CELL_AIM_OFFSET, 0.05);
        assertTrue(BioBuzz.CELL_AIM_HEIGHT > BioBuzz.CELL_OPENING_BOTTOM);
        assertTrue(BioBuzz.CELL_AIM_HEIGHT < BioBuzz.CELL_OPENING_TOP);
    }

    @Test
    public void startingCellsMatchTheSetupRule() {
        Hive red = new Hive(Alliance.RED);
        Hive blue = new Hive(Alliance.BLUE);
        assertEquals(Hive.Cell.NEAR, red.getUpCell());
        assertEquals(Hive.Cell.FAR, blue.getUpCell());

        FieldTarget redTarget = red.target();
        assertEquals(59.25, redTarget.x, EPS);
        assertEquals(72 - BioBuzz.CELL_AIM_OFFSET, redTarget.y, EPS);
        FieldTarget blueTarget = blue.target();
        assertEquals(84.75, blueTarget.x, EPS);
        assertEquals(72 + BioBuzz.CELL_AIM_OFFSET, blueTarget.y, EPS);

        red.tipped();
        assertEquals(Hive.Cell.FAR, red.getUpCell());
        assertEquals(72 + BioBuzz.CELL_AIM_OFFSET, red.target().y, EPS);
        assertEquals(1, red.getTipCount());
    }

    @Test
    public void blueIsRedRotated180() {
        for (Hive.Cell cell : Hive.Cell.values()) {
            Hive red = new Hive(Alliance.RED);
            red.setUpCell(cell);
            Hive blue = new Hive(Alliance.BLUE);
            blue.setUpCell(cell.other());
            FieldTarget rotated = red.target().rotate180(144);
            assertEquals(rotated.x, blue.target().x, EPS);
            assertEquals(rotated.y, blue.target().y, EPS);
        }
        BioBuzzPaths redPaths = new BioBuzzPaths(Alliance.RED);
        BioBuzzPaths bluePaths = new BioBuzzPaths(Alliance.BLUE);
        Pose rotated = redPaths.firstShot().rotate180(144);
        assertEquals(rotated.x, bluePaths.firstShot().x, EPS);
        assertEquals(rotated.y, bluePaths.firstShot().y, EPS);
        assertEquals(rotated.heading, bluePaths.firstShot().heading, EPS);
    }

    @Test
    public void shootingPosesAreInFrontOfTheOpening() {
        for (Alliance alliance : Alliance.values()) {
            Hive hive = new Hive(alliance);
            for (int tip = 0; tip < 2; tip++) {
                Pose spot = hive.shootingPose(36, 9);
                assertTrue(hive.isInFront(spot.position(), Math.toRadians(20)));
                assertTrue(BioBuzz.robotOnOwnSide(spot, alliance));
                assertTrue(BioBuzz.distanceToFrame(spot.position()) > BioBuzz.ROBOT_RADIUS);
                assertEquals(spot.angleTo(hive.target().position()), spot.heading, EPS);
                hive.tipped();
            }
            Vector2d behind = hive.target().position().minus(hive.openingDirection().times(30));
            assertFalse(hive.isInFront(behind, Math.toRadians(35)));
        }
    }

    @Test
    public void startPositionsFollowRuleG304() {
        for (Alliance alliance : Alliance.values()) {
            for (StartPosition position : StartPosition.values()) {
                Pose start = position.pose(alliance);
                String name = alliance + " " + position;
                assertTrue(name + " own side", BioBuzz.robotOnOwnSide(start, alliance));
                assertEquals(name + " touching a wall", BioBuzz.ROBOT_HALF_SIZE, BioBuzz.distanceToWalls(start.position()), 0.01);
                assertFalse(name + " in the LOADING ZONE", BioBuzz.robotInLoadingZone(start, alliance));
                for (Vector2d flower : flowers(alliance)) {
                    assertTrue(name + " clear of FLOWER", start.position().distanceTo(flower) > BioBuzz.ROBOT_RADIUS + 4);
                }
            }
        }
    }

    @Test
    public void parkPoseCountsAsPark() {
        for (Alliance alliance : Alliance.values()) {
            BioBuzzPaths paths = new BioBuzzPaths(alliance);
            assertTrue(BioBuzz.robotInLoadingZone(paths.park(), alliance));
            assertTrue(BioBuzz.robotInLoadingZone(paths.parkHiveSlot(), alliance));
            assertTrue(BioBuzz.robotInLoadingZone(paths.parkCornerSlot(), alliance));
            double gap = paths.parkHiveSlot().distanceTo(paths.parkCornerSlot()) - 2 * BioBuzz.ROBOT_HALF_SIZE;
            assertTrue("two robots fit in the LOADING ZONE, gap " + gap, gap >= 3);
        }
    }

    @Test
    public void everyPathStaysSafe() {
        for (Alliance alliance : Alliance.values()) {
            BioBuzzPaths paths = new BioBuzzPaths(alliance);
            for (PathChain chain : allPaths(paths)) {
                for (int index = 0; index < chain.size(); index++) {
                    Path path = chain.getPath(index);
                    for (int sample = 0; sample <= 50; sample++) {
                        Vector2d point = path.getCurve().point(sample / 50.0);
                        String where = alliance + " path point " + point;
                        assertTrue(where + " hits the HIVE frame", BioBuzz.distanceToFrame(point) >= BioBuzz.ROBOT_RADIUS - 0.01);
                        assertTrue(where + " leaves the field", BioBuzz.distanceToWalls(point) >= BioBuzz.ROBOT_HALF_SIZE - 0.01);
                        assertTrue(where + " crosses to the other side", BioBuzz.robotOnOwnSide(new Pose(point.x, point.y), alliance));
                    }
                }
            }
        }
    }

    @Test
    public void safePathGoesAroundTheFrame() {
        Pose nearSide = new Pose(55, 20, 0);
        Pose farSide = new Pose(55, 124, 0);
        PathChain chain = BioBuzz.safePath(nearSide, farSide, Alliance.RED);
        assertTrue(BioBuzz.minimumFrameClearance(chain) >= BioBuzz.ROBOT_RADIUS);
        PathChain blue = BioBuzz.safePath(nearSide.rotate180(144), farSide.rotate180(144), Alliance.BLUE);
        assertTrue(BioBuzz.minimumFrameClearance(blue) >= BioBuzz.ROBOT_RADIUS);
    }

    @Test
    public void fullAutonomousDrivingFitsInThirtySeconds() {
        for (Alliance alliance : Alliance.values()) {
            for (StartPosition start : StartPosition.values()) {
                BioBuzzPaths paths = new BioBuzzPaths(alliance);
                SimulatedRobot robot = new SimulatedRobot();
                Follower follower = new Follower(robot, robot, new FollowerConstants().brakingDeceleration(90), robot.clock);
                follower.setStartingPose(paths.start(start));
                List<PathChain> route = Arrays.asList(
                        paths.startToFirstShot(start),
                        paths.firstShotToWallFlower(),
                        paths.wallFlowerToSecondShot(),
                        paths.secondShotToPark());
                for (PathChain chain : route) {
                    follower.followPath(chain);
                    double legStart = robot.clock.seconds();
                    while (follower.isBusy() && robot.clock.seconds() - legStart < 8) {
                        follower.update();
                        robot.step(0.01);
                    }
                    assertFalse(alliance + " " + start + " leg did not finish", follower.isBusy());
                    assertFalse(alliance + " " + start + " got stuck", follower.wasStuck());
                    assertTrue(robot.getPose().distanceTo(chain.getEndPose()) < 1.5);
                }
                double drivingTime = robot.clock.seconds();
                System.out.printf("%s %s: driving %.1f s, leaves %.1f s for shooting and pickups%n",
                        alliance, start, drivingTime, 30 - drivingTime);
                assertTrue(drivingTime < 18);
                assertTrue(BioBuzz.robotInLoadingZone(robot.getPose(), alliance));
            }
        }
    }

    @Test
    public void supportRouteStaysOnTheSecondHalfAndParks() {
        for (Alliance alliance : Alliance.values()) {
            BioBuzzPaths paths = new BioBuzzPaths(alliance);
            Hive.Cell second = Hive.startingUpCell(alliance).other();
            SimulatedRobot robot = new SimulatedRobot();
            Follower follower = new Follower(robot, robot, new FollowerConstants().brakingDeceleration(90), robot.clock);
            follower.setStartingPose(paths.start(StartPosition.OTHER_SIDE));
            List<PathChain> route = Arrays.asList(
                    paths.startToFarFlower(StartPosition.OTHER_SIDE),
                    paths.farFlowerToPark());
            for (PathChain chain : route) {
                follower.followPath(chain);
                double legStart = robot.clock.seconds();
                while (follower.isBusy() && robot.clock.seconds() - legStart < 8) {
                    follower.update();
                    robot.step(0.01);
                    assertEquals(alliance + " SUPPORT left its half at " + robot.getPose(), second,
                            TargetSelector.halfOf(robot.getPose().position()));
                }
                assertFalse(follower.isBusy());
            }
            HiveAiming aiming = new HiveAiming(new Hive(alliance), new TargetSelector(), new ShotSolver());
            aiming.getHive().tipped();
            aiming.update(paths.farFlowerPickup(), Pose.ZERO);
            assertTrue(alliance + " SUPPORT can shoot from the FLOWER: " + aiming.advice(), aiming.isReady());
            System.out.printf("%s SUPPORT: driving %.1f s, shot from the FLOWER: %.1f in%n",
                    alliance, robot.clock.seconds(), aiming.getShot().distance);
            assertTrue(robot.clock.seconds() < 10);
            assertTrue(BioBuzz.robotInLoadingZone(robot.getPose(), alliance));
        }
    }

    @Test
    public void cycleRouteStaysOnTheFirstHalfUntilItParks() {
        for (Alliance alliance : Alliance.values()) {
            BioBuzzPaths paths = new BioBuzzPaths(alliance);
            Hive.Cell first = Hive.startingUpCell(alliance);
            SimulatedRobot robot = new SimulatedRobot();
            Follower follower = new Follower(robot, robot, new FollowerConstants().brakingDeceleration(90), robot.clock);
            follower.setStartingPose(paths.start(StartPosition.CELL_SIDE));
            List<PathChain> inHalf = Arrays.asList(
                    paths.startToFirstShot(StartPosition.CELL_SIDE),
                    paths.firstShotToWallFlower(),
                    paths.wallFlowerToFirstShot());
            for (PathChain chain : inHalf) {
                follower.followPath(chain);
                double legStart = robot.clock.seconds();
                while (follower.isBusy() && robot.clock.seconds() - legStart < 8) {
                    follower.update();
                    robot.step(0.01);
                    assertEquals(alliance + " CYCLE left its half at " + robot.getPose(), first,
                            TargetSelector.halfOf(robot.getPose().position()));
                }
                assertFalse(follower.isBusy());
            }
            double cycleDriving = robot.clock.seconds();

            // Own TIP lowers the first CELL, the partner's TIP raises it again: shoot from the same spot.
            HiveAiming aiming = new HiveAiming(new Hive(alliance), new TargetSelector(), new ShotSolver());
            aiming.getHive().tipped();
            aiming.update(paths.firstShot(), Pose.ZERO);
            assertFalse(alliance + " CYCLE must wait while its CELL is down", aiming.isReady());
            assertTrue(aiming.advice(), aiming.advice().contains("collect here"));
            aiming.getHive().tipped();
            aiming.update(paths.firstShot(), Pose.ZERO);
            assertTrue(alliance + " CYCLE second shot: " + aiming.advice(), aiming.isReady());

            follower.followPath(paths.firstShotToParkHiveSlot());
            double parkStart = robot.clock.seconds();
            while (follower.isBusy() && robot.clock.seconds() - parkStart < 8) {
                follower.update();
                robot.step(0.01);
            }
            assertFalse(follower.isBusy());
            assertTrue(BioBuzz.robotInLoadingZone(robot.getPose(), alliance));
            double parkDriving = robot.clock.seconds() - parkStart;

            // Worst case per volley: 1.5 s waiting for the shooter + 1.6 s feeding. Second volley not before 12 s.
            double volley = 3.1;
            double readyAgain = cycleDriving + volley + 0.8;
            double finished = Math.max(readyAgain, 12.0) + volley + parkDriving;
            System.out.printf("%s CYCLE: driving %.1f s in its half + %.1f s to PARK, done by %.1f s%n",
                    alliance, cycleDriving, parkDriving, finished);
            assertTrue(alliance + " CYCLE must finish before the park reserve", finished < 26);
        }
    }

    private static List<Vector2d> flowers(Alliance alliance) {
        return Arrays.asList(
                BioBuzz.forAlliance(BioBuzz.RED_WALL_FLOWER, alliance),
                BioBuzz.forAlliance(BioBuzz.RED_FAR_FLOWER, alliance));
    }

    private static List<PathChain> allPaths(BioBuzzPaths paths) {
        return Arrays.asList(
                paths.startToFirstShot(StartPosition.CELL_SIDE),
                paths.startToFirstShot(StartPosition.ALLIANCE_WALL),
                paths.startToFirstShot(StartPosition.OTHER_SIDE),
                paths.firstShotToWallFlower(),
                paths.wallFlowerToSecondShot(),
                paths.wallFlowerToFirstShot(),
                paths.firstShotToGarden(),
                paths.gardenToSecondShot(),
                paths.secondShotToFarFlower(),
                paths.startToFarFlower(StartPosition.OTHER_SIDE),
                paths.startToFarFlower(StartPosition.CELL_SIDE),
                paths.farFlowerToSecondShot(),
                paths.secondShotToPark(),
                paths.farFlowerToPark(),
                paths.firstShotToPark(),
                paths.firstShotToParkHiveSlot(),
                paths.startToPark(StartPosition.CELL_SIDE),
                paths.startToPark(StartPosition.ALLIANCE_WALL),
                paths.startToPark(StartPosition.OTHER_SIDE));
    }
}
