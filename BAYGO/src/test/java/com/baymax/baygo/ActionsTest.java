package com.baymax.baygo;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.baymax.baygo.actions.Action;
import com.baymax.baygo.actions.ActionRunner;
import com.baymax.baygo.actions.Actions;
import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.follower.FollowerConstants;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.paths.PathBuilder;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class ActionsTest {
    @Test
    public void sequenceRunsStepsInOrder() {
        ManualClock clock = new ManualClock();
        List<String> log = new ArrayList<>();
        ActionRunner runner = new ActionRunner();
        runner.run(Actions.sequence(
                Actions.instant(() -> log.add("a")),
                Actions.waitSeconds(0.5, clock),
                Actions.instant(() -> log.add("b"))));

        runner.update();
        assertEquals(Arrays.asList("a"), log);
        clock.advance(0.3);
        runner.update();
        assertEquals(Arrays.asList("a"), log);
        clock.advance(0.3);
        runner.update();
        assertEquals(Arrays.asList("a", "b"), log);
        assertFalse(runner.isBusy());
    }

    @Test
    public void raceStopsWhenTheFirstActionFinishes() {
        ManualClock clock = new ManualClock();
        boolean[] cancelled = new boolean[1];
        Action endless = new Action() {
            @Override
            public boolean update() {
                return false;
            }

            @Override
            public void end(boolean interrupted) {
                cancelled[0] = interrupted;
            }
        };
        ActionRunner runner = new ActionRunner();
        runner.run(Actions.race(endless, Actions.waitSeconds(1, clock)));
        runner.update();
        clock.advance(1.1);
        runner.update();
        assertFalse(runner.isBusy());
        assertTrue(cancelled[0]);
    }

    @Test
    public void autonomousRoutineDrivesThePaths() {
        SimulatedRobot robot = new SimulatedRobot();
        Follower follower = new Follower(robot, robot, new FollowerConstants().brakingDeceleration(90), robot.clock);
        follower.setStartingPose(Pose.ZERO);
        Pose score = Pose.degrees(30, 0, 0);
        Pose pickup = Pose.degrees(30, 24, 90);
        List<String> log = new ArrayList<>();

        ActionRunner runner = new ActionRunner();
        runner.run(Actions.sequence(
                Actions.follow(follower, new PathBuilder(Pose.ZERO).lineTo(score).build()),
                Actions.instant(() -> log.add("scored")),
                Actions.waitSeconds(0.3, robot.clock),
                Actions.follow(follower, new PathBuilder(score).lineTo(pickup).build()),
                Actions.instant(() -> log.add("picked up"))));

        while (runner.isBusy() && robot.clock.seconds() < 10) {
            follower.update();
            runner.update();
            robot.step(0.01);
        }
        assertFalse(runner.isBusy());
        assertEquals(Arrays.asList("scored", "picked up"), log);
        assertEquals(pickup.x, robot.getPose().x, 1.0);
        assertEquals(pickup.y, robot.getPose().y, 1.0);
    }
}
