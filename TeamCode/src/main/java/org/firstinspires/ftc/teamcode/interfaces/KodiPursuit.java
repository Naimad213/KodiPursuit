package org.firstinspires.ftc.teamcode.interfaces;

import org.firstinspires.ftc.teamcode.util.PursuitController;

/**
 * The path follower. {@code goTo(x, y)} queues a waypoint in millimetres and keeps the heading target;
 * {@code goTo(x, y, theta)} also sets an end heading in degrees (counter-clockwise positive); non-finite values are
 * ignored. Each call returns the same follower, which is why calls chain. {@code execute()} takes the queue (emptying it
 * so the next chain starts fresh) and drives it on a background thread, returning at once.
 * {@code finished()} is true when no path runs, {@code status()} says how the last one ended, {@code waypointIndex()} is
 * the waypoint being chased (-1 if none ran), {@code kill()} stops the path and the robot, and {@code shutdown()} also
 * stops the localization thread (call it at the end of the OpMode).
 */
public interface KodiPursuit {
    KodiPursuit goTo(double x, double y);

    KodiPursuit goTo(double x, double y, double theta);

    KodiPursuit execute();

    void printTelemetry();

    boolean finished();

    PursuitController.Status status();

    int waypointIndex();

    void kill();

    void shutdown();
}
