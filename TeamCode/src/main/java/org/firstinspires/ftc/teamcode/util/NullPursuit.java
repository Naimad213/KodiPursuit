package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;

import java.util.List;

/** Returned by a lenient builder when setup failed: every call is safe and does nothing, and the problems show on telemetry. */
public final class NullPursuit implements KodiPursuit {
    private final Telemetry telemetry;
    private final List<String> problems;

    public NullPursuit(Telemetry telemetry, List<String> problems) {
        this.telemetry = telemetry;
        this.problems = problems;
    }

    public List<String> getProblems() {
        return problems;
    }

    @Override public KodiPursuit goTo(double x, double y) { return this; }
    @Override public KodiPursuit goTo(double x, double y, double theta) { return this; }
    @Override public KodiPursuit execute() { return this; }

    @Override
    public void printTelemetry() {
        if (telemetry == null) return;
        telemetry.addLine("KodiPursuit NOT RUNNING - setup problems:");
        for (String p : problems) telemetry.addLine(" - " + p);
    }

    @Override public Command asCommand() { return Command.NOOP; }
    @Override public int waypointIndex() { return -1; }
    @Override public boolean finished() { return true; }
    @Override public PursuitController.Status status() { return PursuitController.Status.IDLE; }
    @Override public void kill() { }
    @Override public void shutdown() { }
}
