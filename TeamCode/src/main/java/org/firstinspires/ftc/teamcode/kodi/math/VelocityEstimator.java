package org.firstinspires.ftc.teamcode.kodi.math;

/**
 * Velocity from pose changes, for localizers that only report a position (two dead wheels). It keeps one reference:
 * the time AND the pose of the last refresh, advanced together. A call that arrives less than {@link #MIN_DT_SEC}
 * after the reference changes nothing and keeps the last velocity, so the next refresh divides the whole displacement
 * since the reference by the whole time since the reference (never a short displacement by a long time). Units:
 * millimetres, degrees, seconds; {@code omega} is degrees per second, counter-clockwise positive. No FTC classes, so it
 * runs on a plain JVM.
 */
public final class VelocityEstimator {
    public static final double MIN_DT_SEC = 1e-3;

    public double vx, vy, omega;

    private boolean primed;
    private double refT, refX, refY, refHeading;

    /** Forgets the reference and the velocity; the next {@code update} only sets the reference. */
    public void reset() {
        primed = false;
        vx = vy = omega = 0;
    }

    /** @return true when the velocity was refreshed (or the reference was first set), false when it was kept. */
    public boolean update(double tSec, double x, double y, double headingDeg) {
        if (!Double.isFinite(tSec) || !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingDeg)) {
            return false;
        }
        if (!primed) {
            setReference(tSec, x, y, headingDeg);
            primed = true;
            vx = vy = omega = 0;
            return true;
        }
        double dt = tSec - refT;
        if (!(dt >= MIN_DT_SEC)) return false;
        vx = (x - refX) / dt;
        vy = (y - refY) / dt;
        omega = MathUtil.angleDiffDeg(headingDeg, refHeading) / dt;
        setReference(tSec, x, y, headingDeg);
        return true;
    }

    private void setReference(double tSec, double x, double y, double headingDeg) {
        refT = tSec;
        refX = x;
        refY = y;
        refHeading = headingDeg;
    }
}
