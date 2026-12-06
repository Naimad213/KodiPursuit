package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.math.MathUtil;

/**
 * Interprets the "push the robot by hand" localization check. Pure logic. Expected frame: robot forward = +Y, robot
 * right = +X, turning counter-clockwise = heading increases. A push shorter than {@link #MIN_MOVE_MM} or a turn smaller
 * than {@link #MIN_TURN_DEG} is not trusted, and a failing {@link Result} names the fix (for example
 * {@code .pinpointForwardIsX(true)}); {@code toString()} gives a "PASS ..." or "FAIL ..." line ready for telemetry.
 */
public final class LocalizationDiagnosis {
    private LocalizationDiagnosis() {
    }

    public static final double MIN_MOVE_MM = 80;
    public static final double MIN_TURN_DEG = 30;

    public static final class Result {
        public final boolean ok;
        public final String message;

        Result(boolean ok, String message) {
            this.ok = ok;
            this.message = message;
        }

        @Override public String toString() {
            return (ok ? "PASS " : "FAIL ") + message;
        }
    }

    public static Result forward(double dx, double dy) {
        return axis(dx, dy, "forward", 'y');
    }

    public static Result right(double dx, double dy) {
        return axis(dx, dy, "right", 'x');
    }

    private static Result axis(double dx, double dy, String direction, char expected) {
        double main = Math.hypot(dx, dy);
        if (!(main >= MIN_MOVE_MM)) {
            return new Result(false, "Pose barely changed (" + fmt(main) + " mm) pushing " + direction
                    + ": check the pods/Pinpoint are connected and the wheels touch the floor.");
        }
        double got = expected == 'y' ? dy : dx;
        double other = expected == 'y' ? dx : dy;
        String gotAxis = expected == 'y' ? "Y" : "X";
        String otherAxis = expected == 'y' ? "X" : "Y";

        if (Math.abs(other) > Math.abs(got) * 2) {
            if (expected == 'y' && Math.abs(other) > 0) {
                return new Result(false, "Pushing forward changed X (" + fmt(dx) + " mm) instead of Y. "
                        + "Your localization has forward = X. Use .pinpointForwardIsX(true) for a Pinpoint, "
                        + "or swap the two dead wheels.");
            }
            return new Result(false, "Sliding right changed " + otherAxis + " instead of " + gotAxis
                    + " (" + fmt(dx) + ", " + fmt(dy) + "). The axes are swapped: check the pod ports/offsets.");
        }
        if (got < 0) {
            return new Result(false, "Moving " + direction + " made " + gotAxis + " go DOWN (" + fmt(got)
                    + " mm). Flip that encoder's direction (Pinpoint EncoderDirection or .encoderDirections(...)).");
        }
        if (Math.abs(other) > 0.35 * Math.abs(got)) {
            return new Result(true, direction + " OK, but it also moved " + fmt(other) + " mm on " + otherAxis
                    + ": that may just be your push, otherwise check the pod offsets.");
        }
        return new Result(true, direction + " = +" + gotAxis + " (" + fmt(got) + " mm)  OK");
    }

    public static Result counterClockwise(double beforeDeg, double afterDeg) {
        double d = MathUtil.angleDiffDeg(afterDeg, beforeDeg);
        if (Math.abs(d) < MIN_TURN_DEG) {
            return new Result(false, "Heading barely changed (" + fmt(d) + " deg): check the IMU / Pinpoint.");
        }
        if (d < 0) {
            return new Result(false, "Turning counter-clockwise made the heading go DOWN (" + fmt(d)
                    + " deg). Heading must increase counter-clockwise: check the hub orientation "
                    + "(logo/USB directions) or the Pinpoint mounting.");
        }
        return new Result(true, "counter-clockwise = heading UP (" + fmt(d) + " deg)  OK");
    }

    private static String fmt(double v) {
        return String.format("%.0f", v);
    }
}
