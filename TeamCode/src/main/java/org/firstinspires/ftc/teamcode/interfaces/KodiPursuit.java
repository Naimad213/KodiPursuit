package org.firstinspires.ftc.teamcode.interfaces;

/**
 * Main interface for path following and movement control.
 */
public interface KodiPursuit {

    /**
     * Adds a movement target.
     */
    KodiPursuit goTo(double x, double y);

    /**
     * Adds a movement target with a specific end heading.
     */
    KodiPursuit goTo(double x, double y, double theta);

    /**
     * Starts the path execution in a background thread.
     */
    KodiPursuit execute();

    /**
     * Prints pathing status to telemetry.
     */
    void printTelemetry();

    /**
     * Returns true if the path is finished or stopped.
     */
    boolean finished();

    /**
     * Stops all movement and threads immediately.
     */
    void kill();
}
