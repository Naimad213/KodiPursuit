package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.util.Point;

/**
 * Measures how a test run went: overshoot past the target, sideways drift from the straight line,
 * heading overshoot, time. Pure logic (no FTC classes). Units: millimetres, degrees, seconds.
 */
public final class PathMetrics {
    private final double sx, sy, startTheta;
    private final double length, ux, uy;
    private final double turn;

    private double maxOvershoot, maxCross, maxHeadingOvershoot;
    private double lastX, lastY;
    private double firstTime = Double.NaN, lastTime;

    public PathMetrics(Point start, double targetX, double targetY, double targetTheta) {
        sx = start.x;
        sy = start.y;
        startTheta = start.theta;
        double dx = targetX - sx, dy = targetY - sy;
        length = Math.hypot(dx, dy);
        ux = length > MathUtil.EPSILON ? dx / length : 0;
        uy = length > MathUtil.EPSILON ? dy / length : 0;
        turn = Double.isNaN(targetTheta) ? 0 : MathUtil.angleDiffDeg(targetTheta, startTheta);
        lastX = sx;
        lastY = sy;
    }

    public void record(Point pose, double timeSec) {
        if (Double.isNaN(firstTime)) firstTime = timeSec;
        lastTime = timeSec;
        lastX = pose.x;
        lastY = pose.y;
        if (length > MathUtil.EPSILON) {
            double rx = pose.x - sx, ry = pose.y - sy;
            double along = rx * ux + ry * uy;
            double cross = Math.abs(rx * uy - ry * ux);
            maxOvershoot = Math.max(maxOvershoot, along - length);
            maxCross = Math.max(maxCross, cross);
        }
        if (Math.abs(turn) > MathUtil.EPSILON) {
            double progress = MathUtil.angleDiffDeg(pose.theta, startTheta);
            maxHeadingOvershoot = Math.max(maxHeadingOvershoot, Math.signum(turn) * progress - Math.abs(turn));
        }
    }

    public double getLengthMm() { return length; }
    public double getTurnDeg() { return turn; }
    public double getMaxOvershootMm() { return Math.max(0, maxOvershoot); }
    public double getMaxCrossTrackMm() { return maxCross; }
    public double getMaxHeadingOvershootDeg() { return Math.max(0, maxHeadingOvershoot); }
    public double getDurationSec() { return Double.isNaN(firstTime) ? 0 : lastTime - firstTime; }

    public double getFinalErrorMm(double targetX, double targetY) {
        return Math.hypot(targetX - lastX, targetY - lastY);
    }
}
