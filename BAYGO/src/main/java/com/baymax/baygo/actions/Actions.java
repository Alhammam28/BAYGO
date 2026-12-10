package com.baymax.baygo.actions;

import com.baymax.baygo.follower.Follower;
import com.baymax.baygo.paths.Path;
import com.baymax.baygo.paths.PathChain;
import com.baymax.baygo.util.Clock;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Ready-made actions. A whole autonomous reads like a recipe:
 * <pre>
 * Action auto = Actions.sequence(
 *         Actions.follow(follower, toScore),
 *         Actions.instant(shooter::fire),
 *         Actions.waitSeconds(0.4),
 *         Actions.parallel(
 *                 Actions.follow(follower, toPickup),
 *                 Actions.instant(intake::start)));
 * </pre>
 */
public final class Actions {
    private Actions() {
    }

    /** Runs code once and finishes immediately. */
    public static Action instant(Runnable runnable) {
        return new Action() {
            @Override
            public void start() {
                runnable.run();
            }

            @Override
            public boolean update() {
                return true;
            }
        };
    }

    /** Runs code every loop and never finishes on its own; use it inside {@link #race}. */
    public static Action forever(Runnable everyLoop) {
        return () -> {
            everyLoop.run();
            return false;
        };
    }

    public static Action waitSeconds(double seconds) {
        return waitSeconds(seconds, Clock.SYSTEM);
    }

    public static Action waitSeconds(double seconds, Clock clock) {
        return new Action() {
            private double startTime;

            @Override
            public void start() {
                startTime = clock.seconds();
            }

            @Override
            public boolean update() {
                return clock.seconds() - startTime >= seconds;
            }
        };
    }

    /** Waits until {@code condition} becomes true, for example a sensor seeing a game piece. */
    public static Action waitUntil(BooleanSupplier condition) {
        return condition::getAsBoolean;
    }

    /** Follows a chain and finishes when the robot arrives (it keeps holding the end pose). */
    public static Action follow(Follower follower, PathChain chain) {
        return follow(follower, chain, true);
    }

    public static Action follow(Follower follower, Path path) {
        return follow(follower, PathChain.of(path), true);
    }

    public static Action follow(Follower follower, PathChain chain, boolean holdEnd) {
        return new Action() {
            @Override
            public void start() {
                follower.followPath(chain, holdEnd);
            }

            @Override
            public boolean update() {
                return !follower.isBusy();
            }

            @Override
            public void end(boolean interrupted) {
                if (interrupted) {
                    follower.holdPoint(follower.getPose());
                }
            }
        };
    }

    /**
     * Builds the path when the action starts, from wherever the robot is then, for example
     * {@code Actions.follow(follower, () -> follower.pathTo(PARK))}.
     */
    public static Action follow(Follower follower, Supplier<PathChain> pathMaker) {
        return new Action() {
            @Override
            public void start() {
                follower.followPath(pathMaker.get(), true);
            }

            @Override
            public boolean update() {
                return !follower.isBusy();
            }

            @Override
            public void end(boolean interrupted) {
                if (interrupted) {
                    follower.holdPoint(follower.getPose());
                }
            }
        };
    }

    /** Turns in place to a field heading (radians). */
    public static Action turnTo(Follower follower, double heading) {
        return new Action() {
            @Override
            public void start() {
                follower.turnTo(heading);
            }

            @Override
            public boolean update() {
                return !follower.isBusy();
            }
        };
    }

    /** Runs actions one after another. */
    public static Action sequence(Action... actions) {
        return new SequentialAction(actions);
    }

    /** Runs actions together and finishes when all of them are done. */
    public static Action parallel(Action... actions) {
        return new ParallelAction(actions, false);
    }

    /** Runs actions together and finishes as soon as one is done (the others are cancelled). */
    public static Action race(Action... actions) {
        return new ParallelAction(actions, true);
    }

    /** Cancels {@code action} if it takes longer than {@code seconds}. */
    public static Action timeout(Action action, double seconds) {
        return race(action, waitSeconds(seconds));
    }
}
