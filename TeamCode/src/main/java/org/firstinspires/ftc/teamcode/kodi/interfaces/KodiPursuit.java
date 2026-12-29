package org.firstinspires.ftc.teamcode.kodi.interfaces;

import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use KodiPursuit naming.
 */

/**
 * The Pure Pursuit path controller. {@code goTo(x, y)} queues a waypoint in millimetres and keeps the heading target;
 * {@code goTo(x, y, theta)} also sets an end heading in degrees (counter-clockwise positive); non-finite values are
 * ignored. Each call returns the same KodiPursuit, which is why calls chain. {@code execute()} takes the queue (emptying it
 * so the next chain starts fresh) and drives it from a timer, returning at once. It is a class (not an interface) so that the {@code KodiRobot} can hand it to you while its working parts stay hidden.
 * {@code finished()} is true when no path runs, {@code busy()} is its opposite, {@code nearTarget(r)} is true when the robot is
 * about to stop within r mm of the path's last waypoint, {@code status()} says how the last one ended, {@code waypointIndex()} is
 * the waypoint being chased (-1 if none ran), {@code kill()} stops the path and the robot, and {@code shutdown()} also
 * stops the odometry timer (call it at the end of the OpMode). {@code lockout()} stops the path like {@code kill()} and makes
 * every later {@code execute()} do nothing; an emergency stop uses it so a step-by-step autonomous cannot start its next
 * path afterwards.
 */
public abstract class KodiPursuit {
    public KodiPursuit() {
    }

    public abstract KodiPursuit goTo(double x, double y);

    public abstract KodiPursuit goTo(double x, double y, double theta);

    public abstract KodiPursuit execute();

    public abstract void printTelemetry();

    public abstract boolean finished();

    public abstract boolean busy();

    public abstract boolean nearTarget(double radiusMm);

    public abstract PathStatus status();

    public abstract int waypointIndex();

    public abstract void kill();

    public void lockout() {
        kill();
    }

    public abstract void shutdown();
}
