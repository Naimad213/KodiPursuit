package org.firstinspires.ftc.teamcode.kodi.utils;

/**
 * An immutable snapshot of where the robot is, how fast it moves and where it will coast to a stop. Units:
 * millimetres, mm/s and degrees (heading rate in degrees per second, counter-clockwise positive); the frame is the same
 * as {@link Point} (field +X = robot right at heading 0). It holds the pose, the raw field-frame velocity, the low-pass
 * filtered velocity the prediction uses, and the predicted stop point (same heading as the pose). {@code still} builds
 * a robot that is not moving (predicted stop = pose), {@code speed} is the filtered speed in mm/s and
 * {@code glideDistance} the distance from the pose to the predicted stop. Published as one object so a reader never sees
 * a pose and a velocity from different ticks.
 */
public final class MotionState {
    public final Point pose;
    public final double vx, vy;
    public final double omega;
    public final double fvx, fvy;
    public final Point predicted;

    public MotionState(Point pose, double vx, double vy, double omega, double fvx, double fvy, Point predicted) {
        this.pose = pose;
        this.vx = vx;
        this.vy = vy;
        this.omega = omega;
        this.fvx = fvx;
        this.fvy = fvy;
        this.predicted = predicted;
    }

    public static MotionState still(Point pose) {
        return new MotionState(pose, 0, 0, 0, 0, 0, pose);
    }

    public double speed() {
        return Math.hypot(fvx, fvy);
    }

    public double glideDistance() {
        return Math.hypot(predicted.x - pose.x, predicted.y - pose.y);
    }
}
