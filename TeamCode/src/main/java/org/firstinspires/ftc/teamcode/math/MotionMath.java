package org.firstinspires.ftc.teamcode.math;

/**
 * Velocity filtering and glide (coast-to-stop) prediction, with no FTC classes so it runs on a plain JVM. Units:
 * millimetres, mm/s, mm/s^2, degrees. Frame: at heading 0 field +X is the robot's right (strafe) and +Y is forward, the
 * same as {@link PursuitMath} and {@link OdometryMath}. {@code lowPass} is {@code alpha * raw + (1 - alpha) * prev} with
 * alpha clamped to (0, 1] (an alpha of 0 or less means no filtering) and a non-finite sample treated as 0. {@code glide} splits the field velocity into robot-frame
 * forward and sideways parts, stops each over {@code sign(v) * v^2 / (2 * decel)} (capped at {@link #MAX_GLIDE_MM} per
 * axis, with decel floored at {@link #MIN_DECEL}), and rotates the result back to the field, so the axes glide
 * independently and heading is not predicted. {@code fieldFromPinpoint} converts the Pinpoint's X-forward / Y-left pair
 * to X-right / Y-forward.
 */
public final class MotionMath {
    private MotionMath() {
    }

    public static final double MIN_DECEL = 1e-3;

    public static final double MAX_GLIDE_MM = 1500.0;

    public static double lowPass(double prev, double raw, double alpha) {
        double a = Double.isFinite(alpha) && alpha > 0 ? MathUtil.clamp(alpha, 1e-3, 1.0) : 1.0;
        return a * PursuitMath.finiteOr(raw, 0.0) + (1.0 - a) * PursuitMath.finiteOr(prev, 0.0);
    }

    public static void glide(double x, double y, double headingDeg, double vx, double vy,
                             double decelFwd, double decelStrafe, double[] out) {
        double h = PursuitMath.finiteOr(headingDeg, 0.0);
        PursuitMath.fieldToRobot(PursuitMath.finiteOr(vx, 0.0), PursuitMath.finiteOr(vy, 0.0), h, out);
        double gStrafe = axisGlide(out[0], decelStrafe);
        double gFwd = axisGlide(out[1], decelFwd);
        PursuitMath.robotToField(gStrafe, gFwd, h, out);
        out[0] += x;
        out[1] += y;
    }

    public static double axisGlide(double v, double decel) {
        if (!Double.isFinite(v) || !Double.isFinite(decel)) return 0.0;
        double d = Math.max(MIN_DECEL, decel);
        return MathUtil.clamp(Math.signum(v) * v * v / (2.0 * d), -MAX_GLIDE_MM, MAX_GLIDE_MM);
    }

    public static void fieldFromPinpoint(double px, double py, boolean forwardIsX, double[] out) {
        if (forwardIsX) {
            out[0] = -py;
            out[1] = px;
        } else {
            out[0] = px;
            out[1] = py;
        }
    }
}
