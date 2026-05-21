package org.firstinspires.ftc.teamcode.util;


import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;

import java.util.ArrayList;


/**
 * Pure Pursuit path follower implementation.
 */
public class KodiPathing implements KodiPursuit {

    private final KodiLocalization loc;
    private final KodiDrive drive;
    private final Telemetry telemetry;

    private Thread pursuitThread;
    private final ArrayList<Point> waypoints = new ArrayList<>();
    private Point lastPoint, targetPoint;

    private volatile boolean kill = false;

    // Volatile fields for thread-safe telemetry access
    private volatile double t_errX, t_errY, t_errTheta, t_dist;
    private volatile double t_outX, t_outY, t_outR;

    public KodiPathing(KodiDrive drive, Telemetry telemetry, KodiLocalization loc) {
        this.drive = drive;
        this.telemetry = telemetry;
        this.loc = loc;
    }

    @Override
    public KodiPursuit goTo(double x, double y) {
        waypoints.add(new Point(x, y, Double.NaN));
        return this;
    }

    @Override
    public KodiPursuit goTo(double x, double y, double theta) {
        // Normalize theta to 0-360
        double angle = (theta % 360 + 360) % 360;
        waypoints.add(new Point(x, y, angle));
        return this;
    }

    private double minAbs(double x, double y) {
        return (Math.abs(x) < Math.abs(y)) ? x : y;
    }

    private Point getFollowPoint(double m, double b, Point robot, Point target) {
        double xR = robot.x;
        double yR = robot.y;

        if (Math.hypot(target.x - xR, target.y - yR) < KodiConfig.targetR) return target;

        double m2_1 = m * m + 1;
        double xP = (xR + m * yR - m * b) / m2_1;
        double yP = m * xP + b;
        double d = Math.hypot(xP - xR, yP - yR);

        double cosAngle = 1.0 / Math.sqrt(m2_1);
        double offset = cosAngle * (KodiConfig.targetT * d + KodiConfig.targetR)
                * Math.signum(target.x - xP);

        if (Math.abs(target.x - xP) > Math.abs(offset)) {
            double xT = xP + offset;
            double yT = m * xT + b;
            return new Point(xT, yT);
        }

        return target;
    }

    @Override
    public KodiPursuit execute() {
        if (pursuitThread != null && pursuitThread.isAlive()) return this;
        
        kill = false;
        pursuitThread = new Thread(() -> {
            lastPoint = loc.getLocAsPoint();
            double currentTargetTheta = lastPoint.theta;

            KodiPID pidH = new KodiPID(KodiConfig.hA, KodiConfig.hV, KodiConfig.hBr);
            KodiPID pidV = new KodiPID(KodiConfig.vA, KodiConfig.vV, KodiConfig.vBr);
            KodiPID pidR = new KodiPID(KodiConfig.rA, KodiConfig.rV, KodiConfig.rBr);

            for (int i = 0; !kill && i < waypoints.size(); i++) {
                targetPoint = waypoints.get(i);
                
                double dX = targetPoint.x - lastPoint.x;
                double dY = targetPoint.y - lastPoint.y;
                if (Math.abs(dX) < 1e-6) dX = 1e-6; // Prevent div by zero

                double m = dY / dX;
                double b = lastPoint.y - m * lastPoint.x;

                if (!Double.isNaN(targetPoint.theta)) currentTargetTheta = targetPoint.theta;

                boolean pointReached = false;
                while (!kill && !pointReached && !Thread.currentThread().isInterrupted()) {
                    // Update PIDs from config (Dashboard support)
                    pidH.updateCoef(KodiConfig.hA, KodiConfig.hV, KodiConfig.hBr);
                    pidV.updateCoef(KodiConfig.vA, KodiConfig.vV, KodiConfig.vBr);
                    pidR.updateCoef(KodiConfig.rA, KodiConfig.rV, KodiConfig.rBr);

                    Point currentLoc = loc.getLocAsPoint();
                    Point followTarget = getFollowPoint(m, b, currentLoc, targetPoint);

                    double errorX = followTarget.x - currentLoc.x;
                    double errorY = followTarget.y - currentLoc.y;
                    double errorTheta = currentTargetTheta - currentLoc.theta;

                    // Smallest angle rotation
                    errorTheta = minAbs(errorTheta, errorTheta - Math.signum(errorTheta) * 360.0);

                    double outX = pidH.getSpeed2(errorX);
                    double outY = pidV.getSpeed2(errorY);
                    double outR = -pidR.getSpeed2(errorTheta);

                    drive.driveFieldCentric(outX, outY, outR, currentLoc.theta);

                    double distToTarget = Math.hypot(targetPoint.x - currentLoc.x, targetPoint.y - currentLoc.y);

                    // Update telemetry debug values
                    t_errX = errorX; t_errY = errorY; t_errTheta = errorTheta;
                    t_dist = distToTarget;
                    t_outX = outX; t_outY = outY; t_outR = outR;

                    // Condition to move to next waypoint
                    if (i == waypoints.size() - 1 || !Double.isNaN(targetPoint.theta)) {
                        // Last point or point with specific heading: requires precision
                        if (distToTarget <= KodiConfig.toleranceXY && Math.abs(errorTheta) <= KodiConfig.toleranceR) {
                            pointReached = true;
                            pidH.resetSpeed(); pidV.resetSpeed(); pidR.resetSpeed();
                        }
                    } else if (distToTarget < KodiConfig.targetR) {
                        // Intermediate point: just get close enough to transition
                        pointReached = true;
                    }

                    try {
                        Thread.sleep(10); // Loop frequency control
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                }
                lastPoint = targetPoint;
            }
            drive.driveRobotCentric(0, 0, 0);
        });

        pursuitThread.setPriority(Thread.MAX_PRIORITY);
        pursuitThread.start();
        return this;
    }

    @Override
    public void printTelemetry() {
        telemetry.addData("Pathing", finished() ? "FINISHED" : "RUNNING");
        telemetry.addData("Dist to Target", "%.2f cm", t_dist);
        telemetry.addData("Error X/Y/T", "%.2f / %.2f / %.2f", t_errX, t_errY, t_errTheta);
        telemetry.addData("Power X/Y/R", "%.2f / %.2f / %.2f", t_outX, t_outY, t_outR);
    }

    @Override
    public boolean finished() {
        return pursuitThread == null || !pursuitThread.isAlive();
    }

    @Override
    public void kill() {
        kill = true;
        if (pursuitThread != null) pursuitThread.interrupt();
        drive.driveRobotCentric(0, 0, 0);
    }
}
