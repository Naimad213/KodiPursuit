package org.firstinspires.ftc.teamcode.util; // Adaptează pachetul

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;

import java.util.ArrayList;

public class KodiPathing implements KodiPursuit {

    public KodiLocalization loc;
    public KodiDrive drive;
    Telemetry telemetry;

    Thread pursuitThread;
    public ArrayList<Point> waypoints = new ArrayList<>();
    public Point lastPoint, targetPoint;


    volatile boolean kill = false;

    public double t_errX, t_errY, t_errTheta, t_dist;
    public double t_outX, t_outY, t_outR;

    public KodiPathing(KodiDrive drive, Telemetry telemetry, KodiLocalization loc) {
        this.drive = drive;
        this.telemetry = telemetry;
        this.loc = loc;
    }

    public void goTo(double x, double y) {
        waypoints.add(new Point(x, y, Double.NaN));
    }

    public void goTo(double x, double y, double theta) {
        double angle = (int)(theta + 3600) % 360;
        waypoints.add(new Point(x, y, angle));
    }

    public static double minAbs(double x, double y) {
        if (Math.min(Math.abs(x), Math.abs(y)) == Math.abs(x)) return x;
        return y;
    }
    public Point getBestPoint2(double m, double b, Point robot, Point target) {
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

    public void execute() {
        pursuitThread = new Thread(() -> {
            lastPoint = loc.getLocAsPoint();
            double targetTheta = lastPoint.theta;

            KodiPID scH = new KodiPID(KodiConfig.hA, KodiConfig.hV, KodiConfig.hBr);
            KodiPID scV = new KodiPID(KodiConfig.vA, KodiConfig.vV, KodiConfig.vBr);
            KodiPID scR = new KodiPID(KodiConfig.rA, KodiConfig.rV, KodiConfig.rBr);

            for (int i = 0; !kill && i < waypoints.size(); i++) {
                targetPoint = waypoints.get(i);

                double dX = targetPoint.x - lastPoint.x;
                double dY = targetPoint.y - lastPoint.y;

                if (dX == 0) dX = 1e-6;

                double m = dY / dX;
                double b = lastPoint.y - m * lastPoint.x;

                boolean check = false;

                if (!Double.isNaN(targetPoint.theta)) targetTheta = targetPoint.theta;

                while (!kill && !check) {
                    // Update coeficienți live (dacă îi modifici din Dashboard)
                    scH.updateCoef(KodiConfig.hA, KodiConfig.hV, KodiConfig.hBr);
                    scV.updateCoef(KodiConfig.vA, KodiConfig.vV, KodiConfig.vBr);
                    scR.updateCoef(KodiConfig.rA, KodiConfig.rV, KodiConfig.rBr);

                    Point currentLoc = loc.getLocAsPoint();
                    Point target = getBestPoint2(m, b, currentLoc, targetPoint);

                    double errorX = target.x - currentLoc.x;
                    double errorY = target.y - currentLoc.y;
                    double errorTheta = targetTheta - currentLoc.theta;

                    errorTheta = minAbs(errorTheta, errorTheta - Math.signum(errorTheta) * 360.0);

                    double distance = Math.hypot(errorX, errorY);


                    double x = scH.getSpeed2(errorX);
                    double y = scV.getSpeed2(errorY);
                    double r = -scR.getSpeed2(errorTheta);

                    drive.driveFieldCentric(x, y, r, currentLoc.theta);

                    double deltaX = targetPoint.x - currentLoc.x;
                    double deltaY = targetPoint.y - currentLoc.y;
                    double deltaDist = Math.hypot(deltaX, deltaY);


                    t_errX = errorX;
                    t_errY = errorY;
                    t_errTheta = errorTheta;
                    t_dist = deltaDist;
                    t_outX = x;
                    t_outY = y;
                    t_outR = r;

                    if (i == waypoints.size() - 1 || !Double.isNaN(targetPoint.theta)) {
                        if (distance <= KodiConfig.toleranceXY) {
                            check = true;
                        }
                        if (!Double.isNaN(targetPoint.theta) && Math.abs(errorTheta) > KodiConfig.toleranceR) {
                            check = false;
                        }
                        if (check) {
                            scH.resetSpeed();
                            scV.resetSpeed();
                            scR.resetSpeed();
                        }
                    } else if (deltaDist < KodiConfig.targetR) {
                        check = true;
                    }
                }
                lastPoint = targetPoint;
            }
            drive.driveRobotCentric(0, 0, 0);
        });

        pursuitThread.setPriority(Thread.MAX_PRIORITY - 1); // Opțional, ajută la stabilitate
        pursuitThread.start();
    }

    public void printTelemetry() {
        telemetry.addData("Pursuit Status", finished() ? "FINISHED" : "RUNNING");
        telemetry.addLine();
        telemetry.addData("Error X | Y | T", "%.2f | %.2f | %.2f", t_errX, t_errY, t_errTheta);
        telemetry.addData("Target Dist", "%.2f", t_dist);
        telemetry.addData("Output X | Y | R", "%.2f | %.2f | %.2f", t_outX, t_outY, t_outR);
        telemetry.update();
    }

    public boolean finished() {
        return pursuitThread == null || !pursuitThread.isAlive();
    }

    public void kill()  {
        kill = true;
        if (loc != null) {
            loc.killThread();
        }
        if (pursuitThread != null && pursuitThread.isAlive()) {
            pursuitThread.interrupt();
        }
        if (drive != null) {
            drive.driveRobotCentric(0, 0, 0);
        }
    }
}