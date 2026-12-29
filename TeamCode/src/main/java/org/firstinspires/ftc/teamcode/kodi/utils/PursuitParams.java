package org.firstinspires.ftc.teamcode.kodi.utils;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use KodiPursuit naming.
 */

/**
 * Plain snapshot of every pursuit tuning value (no FTC / KodiVisualizer dependency, so the controller stays testable on a
 * normal JVM). Units: millimetres, degrees, seconds, motor power [0..1]. Lookahead radius {@code targetR} (also the
 * "close enough" radius for intermediate waypoints) and gain {@code targetT}; per axis max power, acceleration (power per
 * second) and brake distance (mm, degrees for rotation) for horizontal, vertical and rotation; precision tolerances;
 * the per-waypoint timeout (<= 0 disables it); the velocity filter and the two glide decelerations (mm/s^2).
 * Every value starts at 0 on purpose: gearing, wheels and pulleys differ per robot, so nothing moves until the team
 * sets its own numbers. {@link #missing()} lists the values that must be above 0 before a path may drive (KodiPursuit
 * then ends in {@code NOT_TUNED}); {@code timeoutSec}, {@code kalmanQ} / {@code kalmanR} and the glide decelerations may stay 0
 * (no timeout, unfiltered velocity while either Kalman value is 0, predicted stop = current pose when both glide
 * decelerations are 0). The three accelerations ({@code hA}, {@code vA}, {@code rA}) are required too: at 0 the speed ramp
 * would take minutes.
 * {@link KodiConfig#fill(PursuitParams)} copies the live KodiVisualizer values into one of these.
 */
public final class PursuitParams {
    public double targetR;
    public double targetT;

    public double hV, hA, hBr;
    public double vV, vA, vBr;
    public double rV, rA, rBr;

    public double toleranceXY, toleranceR;

    public double timeoutSec;

    public double kalmanQ, kalmanR;
    public double glideDecelFwd, glideDecelStrafe;

    public String missing() {
        StringBuilder b = new StringBuilder();
        add(b, "hV", hV);
        add(b, "hA", hA);
        add(b, "vV", vV);
        add(b, "vA", vA);
        add(b, "rV", rV);
        add(b, "rA", rA);
        add(b, "targetR", targetR);
        add(b, "targetT", targetT);
        add(b, "toleranceXY", toleranceXY);
        add(b, "toleranceR", toleranceR);
        return b.toString();
    }

    private static void add(StringBuilder b, String name, double value) {
        if (Double.isFinite(value) && value > 0) return;
        if (b.length() > 0) b.append(", ");
        b.append(name);
    }
}
