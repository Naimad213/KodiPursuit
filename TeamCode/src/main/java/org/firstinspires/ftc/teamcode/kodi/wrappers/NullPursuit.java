package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

/** Returned by a lenient builder when setup failed: every call is safe and does nothing, and the problems show on telemetry. */
public final class NullPursuit extends KodiPursuit {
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

    @Override public int waypointIndex() { return -1; }
    @Override public boolean finished() { return false; }
    @Override public boolean busy() { return false; }
    @Override public boolean nearTarget(double radiusMm) { return false; }
    @Override public PathStatus status() { return PathStatus.IDLE; }
    @Override public void kill() { }
    @Override public void shutdown() { }
}
