package com.baymax.baygo.sim;

import com.baymax.baygo.geometry.MathUtil;
import com.baymax.baygo.geometry.Pose;
import com.baymax.baygo.geometry.Vector2d;

import java.util.ArrayList;
import java.util.List;

/**
 * A defense robot for driver practice: it drives at your robot, pushes it for a few seconds (like
 * a real defender trying to shove you off your shooting spot), backs off, and comes again. It
 * pushes through {@link SimulatedMecanum#externalPush}, so the spot lock really has to fight it,
 * and it stays inside the field and out of the obstacles (the HIVE frame).
 */
public final class DefenseBot {
    public enum State {
        /** Waiting at the start. */
        WAITING,
        /** Driving at your robot. */
        CHASING,
        /** Touching your robot and pushing. */
        PUSHING,
        /** Backing away before it comes again. */
        BACKING_OFF
    }

    /** Top speed (in/s). */
    public double topSpeed = 40;
    /** How hard it pushes, as a fraction of your robot's full power (0.3 to 0.4 is a strong defender). */
    public double pushPower = 0.35;
    /** Pushes for this long, then backs off (seconds): pinning rules stop real defenders too. */
    public double pushSeconds = 3;
    /** Backs away for this long before it comes again (seconds). */
    public double backOffSeconds = 1.5;
    /** Waits this long before the first chase (seconds). */
    public double startDelay = 2;
    /** Half its width (inches). */
    public double halfSize = 9;
    /** Field size for the walls (inches), 0 = no walls. */
    public double fieldSize = 144;

    private final SimulatedMecanum target;
    private final List<double[]> obstacles = new ArrayList<>();
    private double x;
    private double y;
    private double heading;
    private Vector2d velocity = Vector2d.ZERO;
    private State state = State.WAITING;
    private double stateTime;
    private int pushes;

    /** A defender starting at {@code start} that goes after {@code target}. */
    public DefenseBot(SimulatedMecanum target, Pose start) {
        this.target = target;
        x = start.x;
        y = start.y;
        heading = start.heading;
    }

    /** A box it cannot drive into, in field inches (for example the HIVE frame). */
    public DefenseBot addObstacle(double minX, double minY, double maxX, double maxY) {
        obstacles.add(new double[] {minX, minY, maxX, maxY});
        return this;
    }

    /** One step of dt seconds. Call it before stepping the target robot. */
    public void step(double dt) {
        stateTime += dt;
        Pose robot = target.getPose();
        Vector2d toRobot = new Vector2d(robot.x - x, robot.y - y);
        double distance = toRobot.norm();
        Vector2d toward = distance > 1e-6 ? toRobot.times(1 / distance) : new Vector2d(1, 0);
        double contact = halfSize + target.robotHalfSize;
        Vector2d wanted = Vector2d.ZERO;

        switch (state) {
            case WAITING:
                if (stateTime >= startDelay) {
                    setState(State.CHASING);
                }
                break;
            case CHASING:
                Vector2d aim = around(new Vector2d(x, y), robot.position());
                Vector2d toAim = aim.minus(new Vector2d(x, y));
                wanted = toAim.norm() > 1e-6 ? toAim.times(topSpeed / toAim.norm()) : Vector2d.ZERO;
                if (distance <= contact + 1) {
                    setState(State.PUSHING);
                    pushes++;
                }
                break;
            case PUSHING:
                // Keep driving into the robot; when it gets away, chase it again.
                wanted = toward.times(topSpeed * 0.5);
                if (distance > contact + 3) {
                    setState(State.CHASING);
                } else if (stateTime >= pushSeconds) {
                    setState(State.BACKING_OFF);
                }
                break;
            case BACKING_OFF:
                wanted = toward.times(-topSpeed * 0.6);
                if (stateTime >= backOffSeconds) {
                    setState(State.CHASING);
                }
                break;
            default:
                break;
        }

        // Simple drivetrain: speed changes at most 150 in/s^2.
        Vector2d change = wanted.minus(velocity);
        double maxChange = 150 * dt;
        if (change.norm() > maxChange) {
            change = change.times(maxChange / change.norm());
        }
        velocity = velocity.plus(change);
        x += velocity.x * dt;
        y += velocity.y * dt;
        if (state != State.BACKING_OFF && velocity.norm() > 2) {
            heading = Math.atan2(velocity.y, velocity.x);
        }

        // Robots do not overlap: the defender stops at your robot's bumper.
        Vector2d offset = new Vector2d(x - robot.x, y - robot.y);
        double apart = offset.norm();
        if (apart < contact) {
            Vector2d out = apart > 1e-6 ? offset.times(1 / apart) : toward.times(-1);
            x = robot.x + out.x * contact;
            y = robot.y + out.y * contact;
            double inward = velocity.x * -out.x + velocity.y * -out.y;
            if (inward > 0) {
                velocity = velocity.plus(out.times(inward));
            }
        }
        stayOnTheField();

        boolean touching = state == State.PUSHING && new Vector2d(x - robot.x, y - robot.y).norm() <= contact + 1;
        if (touching) {
            target.externalPush = toward.times(pushPower);
            // A push on a corner also twists the robot; straight on a side it does not.
            target.externalTurn = 0.3 * pushPower * Math.sin(2 * (Math.atan2(toward.y, toward.x) - robot.heading));
        } else {
            target.externalPush = Vector2d.ZERO;
            target.externalTurn = 0;
        }
    }

    /**
     * Where to drive to reach {@code goal}: the goal itself, or when an obstacle is in the way the
     * next corner (with room for the robot) on the shortest way around it.
     */
    private Vector2d around(Vector2d from, Vector2d goal) {
        for (double[] box : obstacles) {
            double margin = halfSize + 2;
            double[] grown = {box[0] - margin, box[1] - margin, box[2] + margin, box[3] + margin};
            if (!blocked(from, goal, grown)) {
                continue;
            }
            // Shortest way on the corners of the grown box (start, 4 corners, goal).
            Vector2d[] nodes = {
                    from,
                    new Vector2d(grown[0] - 1, grown[1] - 1), new Vector2d(grown[2] + 1, grown[1] - 1),
                    new Vector2d(grown[2] + 1, grown[3] + 1), new Vector2d(grown[0] - 1, grown[3] + 1),
                    goal};
            int count = nodes.length;
            double[] best = new double[count];
            int[] previous = new int[count];
            boolean[] done = new boolean[count];
            java.util.Arrays.fill(best, Double.POSITIVE_INFINITY);
            java.util.Arrays.fill(previous, -1);
            best[0] = 0;
            for (int round = 0; round < count; round++) {
                int current = -1;
                for (int i = 0; i < count; i++) {
                    if (!done[i] && (current < 0 || best[i] < best[current])) {
                        current = i;
                    }
                }
                if (current < 0 || Double.isInfinite(best[current])) {
                    break;
                }
                done[current] = true;
                for (int next = 0; next < count; next++) {
                    if (done[next] || blocked(nodes[current], nodes[next], grown)) {
                        continue;
                    }
                    double length = best[current] + nodes[current].distanceTo(nodes[next]);
                    if (length < best[next]) {
                        best[next] = length;
                        previous[next] = current;
                    }
                }
            }
            if (previous[count - 1] < 0) {
                return goal;   // boxed in: just push toward it
            }
            // Walk back from the goal; the first stop more than 2 in away is where to drive now.
            java.util.List<Integer> way = new java.util.ArrayList<>();
            for (int node = count - 1; node > 0; node = previous[node]) {
                way.add(0, node);
            }
            for (int node : way) {
                if (from.distanceTo(nodes[node]) > 2) {
                    return nodes[node];
                }
            }
            return goal;
        }
        return goal;
    }

    /** True if the straight line a-b goes through the box (a hair smaller, so corners count as clear). */
    private static boolean blocked(Vector2d a, Vector2d b, double[] box) {
        return segmentHitsBox(a, b, box[0] + 0.5, box[1] + 0.5, box[2] - 0.5, box[3] - 0.5);
    }

    /** True if the segment a-b passes through the box (Liang-Barsky clipping). */
    private static boolean segmentHitsBox(Vector2d a, Vector2d b, double minX, double minY, double maxX, double maxY) {
        double dx = b.x - a.x;
        double dy = b.y - a.y;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {a.x - minX, maxX - a.x, a.y - minY, maxY - a.y};
        double enter = 0;
        double leave = 1;
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0) {
                if (q[i] < 0) {
                    return false;
                }
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    enter = Math.max(enter, t);
                } else {
                    leave = Math.min(leave, t);
                }
            }
        }
        return enter <= leave;
    }

    private void setState(State next) {
        state = next;
        stateTime = 0;
    }

    private void stayOnTheField() {
        if (fieldSize > 0) {
            x = MathUtil.clamp(x, halfSize, fieldSize - halfSize);
            y = MathUtil.clamp(y, halfSize, fieldSize - halfSize);
        }
        for (double[] box : obstacles) {
            double overlapLeft = x + halfSize - box[0];
            double overlapRight = box[2] - (x - halfSize);
            double overlapBottom = y + halfSize - box[1];
            double overlapTop = box[3] - (y - halfSize);
            if (overlapLeft <= 0 || overlapRight <= 0 || overlapBottom <= 0 || overlapTop <= 0) {
                continue;
            }
            double smallest = Math.min(Math.min(overlapLeft, overlapRight), Math.min(overlapBottom, overlapTop));
            if (smallest == overlapLeft) {
                x -= overlapLeft;
            } else if (smallest == overlapRight) {
                x += overlapRight;
            } else if (smallest == overlapBottom) {
                y -= overlapBottom;
            } else {
                y += overlapTop;
            }
        }
    }

    /** Stops pushing (for example when practice ends). */
    public void release() {
        target.externalPush = Vector2d.ZERO;
        target.externalTurn = 0;
        setState(State.BACKING_OFF);
    }

    public Pose getPose() {
        return new Pose(x, y, heading);
    }

    public State getState() {
        return state;
    }

    /** True while it is touching your robot and pushing. */
    public boolean isPushing() {
        return state == State.PUSHING && target.externalPush.norm() > 0;
    }

    /** How many times it has come at your robot. */
    public int getPushes() {
        return pushes;
    }
}
