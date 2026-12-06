package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.math.PursuitMath;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

/**
 * The pursuit brain as a plain stepping state machine: feed it the current pose, get back the field-frame power to
 * apply. It owns no threads and touches no hardware, so the same object runs from {@link KodiPathing}'s thread, from a
 * command scheduler, or from a JVM test with a fake clock. Units: millimetres and degrees. {@code start} begins a path
 * (waypoints with a non-finite x/y are dropped, an empty path finishes at once), {@code update} is one control step
 * (pose sanity, timeout, waypoint completion, then lookahead and the per-axis profiles), {@code abort} stops it
 * with a reason and {@code reset} returns it to {@link Status#IDLE}. A path started while {@link PursuitParams#missing()} is not empty
 * ends at once in {@code NOT_TUNED} and never produces power ({@link #notTunedReason()} lists the zero values). A short run of bad pose reads (about 0.5 s at 100 Hz)
 * holds the last good pose; a longer one ends the path with {@code LOCALIZATION_LOST}. The {@link Output} instance is
 * reused every call: its power is in the field frame (rotate by its heading to get robot-frame power) and its rotation
 * is positive = clockwise, matching the drive.
 */
public final class PursuitController {
    public enum Status { IDLE, RUNNING, FINISHED, TIMED_OUT, LOCALIZATION_LOST, KILLED, NOT_TUNED }

    public static final class Output {
        public double x, y;
        public double r;
        public double heading;
        public double errX, errY, errTheta, dist;
        public int index;

        void zero() {
            x = y = r = 0;
        }
    }

    public static final int MAX_BAD_POSES = 50;

    private final DoubleSupplier clock;
    private final Output out = new Output();
    private final double[] tmp = new double[2];

    private final List<Point> path = new ArrayList<>();
    private KodiPID pidH, pidV, pidR;
    private Point lastGood;
    private double segAx, segAy;
    private double currentTargetTheta;
    private int index;
    private double waypointStart;
    private int badPoses;
    private volatile Status status = Status.IDLE;
    private volatile String notTunedReason = "";

    public PursuitController() {
        this(KodiPID::systemSeconds);
    }

    public PursuitController(DoubleSupplier clock) {
        this.clock = clock;
    }

    public Status status() {
        return status;
    }

    public String notTunedReason() {
        return notTunedReason;
    }

    public boolean isRunning() {
        return status == Status.RUNNING;
    }

    public void start(List<Point> waypoints, Point startPose, PursuitParams p) {
        path.clear();
        notTunedReason = p.missing();
        if (!notTunedReason.isEmpty()) {
            out.zero();
            status = Status.NOT_TUNED;
            return;
        }
        for (Point w : waypoints) {
            if (w != null && w.hasFinitePosition()) path.add(w);
        }
        lastGood = (startPose != null && startPose.isFinite()) ? startPose : null;
        badPoses = 0;
        index = 0;
        pidH = new KodiPID(p.hA, p.hV, p.hBr, clock);
        pidV = new KodiPID(p.vA, p.vV, p.vBr, clock);
        pidR = new KodiPID(p.rA, p.rV, p.rBr, clock);
        out.zero();

        if (path.isEmpty() || lastGood == null) {
            status = path.isEmpty() ? Status.FINISHED : Status.LOCALIZATION_LOST;
            return;
        }
        segAx = lastGood.x;
        segAy = lastGood.y;
        currentTargetTheta = lastGood.theta;
        enterWaypoint();
        status = Status.RUNNING;
    }

    private void enterWaypoint() {
        Point t = path.get(index);
        if (!Double.isNaN(t.theta)) currentTargetTheta = MathUtil.normalizeDeg360(t.theta);
        waypointStart = clock.getAsDouble();
        out.index = index;
    }

    private Output end(Status s) {
        status = s;
        out.zero();
        return out;
    }

    public void reset() {
        status = Status.IDLE;
        out.zero();
    }

    public void abort(Status why) {
        if (status == Status.RUNNING || status == Status.IDLE) status = why;
        out.zero();
    }

    public Output update(Point pose, PursuitParams p) {
        if (status != Status.RUNNING) {
            out.zero();
            return out;
        }

        if (pose != null && pose.isFinite()) {
            lastGood = pose;
            badPoses = 0;
        } else if (++badPoses > MAX_BAD_POSES || lastGood == null) {
            return end(Status.LOCALIZATION_LOST);
        }
        Point cur = lastGood;

        if (p.timeoutSec > 0 && clock.getAsDouble() - waypointStart > p.timeoutSec) {
            return end(Status.TIMED_OUT);
        }

        Point target = path.get(index);
        pidH.updateCoef(p.hA, p.hV, p.hBr);
        pidV.updateCoef(p.vA, p.vV, p.vBr);
        pidR.updateCoef(p.rA, p.rV, p.rBr);

        PursuitMath.followPoint(segAx, segAy, target.x, target.y, cur.x, cur.y, p.targetR, p.targetT, tmp);
        double errX = tmp[0] - cur.x;
        double errY = tmp[1] - cur.y;
        double errTheta = MathUtil.angleDiffDeg(currentTargetTheta, cur.theta);
        double dist = Math.hypot(target.x - cur.x, target.y - cur.y);

        out.x = PursuitMath.finiteOr(pidH.getSpeed2(errX), 0);
        out.y = PursuitMath.finiteOr(pidV.getSpeed2(errY), 0);
        out.r = PursuitMath.finiteOr(-pidR.getSpeed2(errTheta), 0);
        out.heading = cur.theta;
        out.errX = errX;
        out.errY = errY;
        out.errTheta = errTheta;
        out.dist = dist;
        out.index = index;

        boolean last = index == path.size() - 1;
        boolean reached;
        if (last || !Double.isNaN(target.theta)) {
            reached = dist <= p.toleranceXY && Math.abs(errTheta) <= p.toleranceR;
            if (reached) {
                pidH.resetSpeed();
                pidV.resetSpeed();
                pidR.resetSpeed();
            }
        } else {
            reached = dist < p.targetR;
        }

        if (reached) {
            segAx = target.x;
            segAy = target.y;
            if (last) {
                status = Status.FINISHED;
                out.zero();
            } else {
                index++;
                enterWaypoint();
            }
        }
        return out;
    }
}
