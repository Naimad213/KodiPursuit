package org.firstinspires.ftc.teamcode.kodi.math;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use KodiPursuit naming.
 */

/**
 * Pure (Android-free) pursuit and drivetrain math: static functions on primitives, unit-tested on a normal JVM.
 * Units: millimetres and degrees. {@code followPoint} projects the robot onto the line through A and B and aims
 * {@code targetR + targetT * crossTrackError} further along it (never less than {@link #MIN_LOOKAHEAD_MM}, so a bad
 * tuning value cannot stall KodiPursuit), or at B itself when that point would pass it. {@code mecanumMix} takes
 * x = strafe right, y = forward, r = rotation (positive = clockwise) and normalises the four wheel powers.
 * {@code fieldToRobot} / {@code robotToField} rotate vectors by a heading in degrees (counter-clockwise positive): field
 * X is strafe-right and field Y is forward at heading 0.
 */
public final class PursuitMath {
    public static final double MIN_LOOKAHEAD_MM = 1.0;

    private PursuitMath() {
    }

    public static void followPoint(double ax, double ay, double bx, double by,
                                   double rx, double ry,
                                   double targetR, double targetT, double[] out) {
        targetR = Math.max(MIN_LOOKAHEAD_MM, finiteOr(targetR, MIN_LOOKAHEAD_MM));
        targetT = Math.max(0.0, finiteOr(targetT, 0.0));
        if (Math.hypot(bx - rx, by - ry) < targetR) {
            out[0] = bx;
            out[1] = by;
            return;
        }
        double dx = bx - ax, dy = by - ay;
        double len = Math.hypot(dx, dy);
        if (len < MathUtil.EPSILON) {
            out[0] = bx;
            out[1] = by;
            return;
        }
        double ux = dx / len, uy = dy / len;

        double along = (rx - ax) * ux + (ry - ay) * uy;
        double px = ax + ux * along;
        double py = ay + uy * along;
        double crossTrack = Math.hypot(px - rx, py - ry);

        double lookahead = targetR + targetT * crossTrack;
        double remaining = (bx - px) * ux + (by - py) * uy;

        if (remaining > lookahead) {
            out[0] = px + ux * lookahead;
            out[1] = py + uy * lookahead;
        } else {
            out[0] = bx;
            out[1] = by;
        }
    }

    public static void mecanumMix(double x, double y, double r, double[] out) {
        double sx = finiteOr(x, 0.0);
        double sy = finiteOr(y, 0.0);
        double sr = finiteOr(r, 0.0);
        double fl = sy + sx + sr;
        double bl = sy - sx + sr;
        double fr = sy - sx - sr;
        double br = sy + sx - sr;
        double denom = Math.max(1.0, Math.max(Math.abs(fl), Math.max(Math.abs(bl),
                Math.max(Math.abs(fr), Math.abs(br)))));
        out[0] = fl / denom;
        out[1] = bl / denom;
        out[2] = fr / denom;
        out[3] = br / denom;
    }

    public static void fieldToRobot(double fieldX, double fieldY, double headingDeg, double[] out) {
        double h = Math.toRadians(headingDeg);
        double c = Math.cos(h), s = Math.sin(h);
        out[0] = fieldX * c + fieldY * s;
        out[1] = -fieldX * s + fieldY * c;
    }

    public static void robotToField(double strafeRight, double forward, double headingDeg, double[] out) {
        double h = Math.toRadians(headingDeg);
        double c = Math.cos(h), s = Math.sin(h);
        out[0] = strafeRight * c - forward * s;
        out[1] = strafeRight * s + forward * c;
    }

    public static double finiteOr(double v, double fallback) {
        return Double.isFinite(v) ? v : fallback;
    }
}
