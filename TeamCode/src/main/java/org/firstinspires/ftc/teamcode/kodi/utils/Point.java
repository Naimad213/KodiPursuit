package org.firstinspires.ftc.teamcode.kodi.utils;

/**
 * A field pose / waypoint. Units are <b>millimetres</b> for {@code x}/{@code y} and <b>degrees</b> for {@code theta}
 * (counter-clockwise positive). A waypoint whose {@code theta} is {@code NaN} means "keep the current heading target".
 * {@code hasFinitePosition} ignores theta; {@code isFinite} requires all three numbers to be finite.
 */
public class Point {
    public double x, y, theta;

    public Point(double x, double y) {
        this.x = x;
        this.y = y;
        this.theta = Double.NaN;
    }

    public Point(double x, double y, double theta) {
        this.x = x;
        this.y = y;
        this.theta = theta;
    }

    public boolean hasFinitePosition() {
        return Double.isFinite(x) && Double.isFinite(y);
    }

    public boolean isFinite() {
        return hasFinitePosition() && Double.isFinite(theta);
    }

    @Override
    public String toString() {
        return "Point(" + x + ", " + y + ", " + theta + ")";
    }
}
