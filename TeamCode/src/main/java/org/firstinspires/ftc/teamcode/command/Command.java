package org.firstinspires.ftc.teamcode.command;

/**
 * A unit of work that runs a little each loop until it says it is done. Because only {@link #run}
 * is abstract, a command can be written as a lambda that returns true once it has finished.
 * {@link #start()} and {@link #cancel()} are optional hooks, and {@link #requirementsMask()} names the
 * subsystems the command owns, so the {@link Scheduler} never runs two commands on the same mechanism.
 */
@FunctionalInterface
public interface Command {
    default void start() {
    }

    boolean run(double dt);

    default void cancel() {
    }

    default int requirementsMask() {
        return 0;
    }

    Command NOOP = dt -> true;
}
