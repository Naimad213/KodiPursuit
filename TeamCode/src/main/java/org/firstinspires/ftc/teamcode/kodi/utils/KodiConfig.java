package org.firstinspires.ftc.teamcode.kodi.utils;

import com.acmerobotics.dashboard.config.Config;

/**
 * Live-tunable constants shown in FTC Dashboard. Units: millimetres, degrees, seconds. {@code TICKS_PER_MM} is the
 * two-wheel encoder scale and, like every value here, starts at 0 until the team sets it (goBILDA 4-bar pod 19.894;
 * for another wheel it is ticks per revolution / (pi * wheel diameter in mm)). {@code targetR} / {@code targetT} are the lookahead (keep targetT above 1.5); {@code hV hA hBr},
 * {@code vV vA vBr}, {@code rV rA rBr} are max power, acceleration per second and brake distance (mm, degrees for
 * rotation); {@code toleranceXY} (mm) and {@code toleranceR} (degrees) decide when a precision waypoint is reached;
 * {@code timeoutSec} aborts a waypoint that takes too long (0 = never); {@code kalmanQ} / {@code kalmanR} (Kalman velocity filter: process and measurement noise, active only when both are above 0), {@code glideDecelFwd}
 * and {@code glideDecelStrafe} (mm/s^2) drive the glide prediction. Defaults come from {@link PursuitParams} so the tests
 * and the robot start from the same numbers, and {@code fill} copies the live values into a {@link PursuitParams}.
 */
@Config
public class KodiConfig {
    public static volatile double TICKS_PER_MM = 0;

    private static final PursuitParams D = new PursuitParams();

    public static volatile double targetR = D.targetR;
    public static volatile double targetT = D.targetT;

    public static volatile double hV = D.hV, hA = D.hA, hBr = D.hBr;
    public static volatile double vV = D.vV, vA = D.vA, vBr = D.vBr;
    public static volatile double rV = D.rV, rA = D.rA, rBr = D.rBr;

    public static volatile double toleranceXY = D.toleranceXY;
    public static volatile double toleranceR = D.toleranceR;

    public static volatile double timeoutSec = D.timeoutSec;

    public static volatile double kalmanQ = D.kalmanQ, kalmanR = D.kalmanR;
    public static volatile double glideDecelFwd = D.glideDecelFwd;
    public static volatile double glideDecelStrafe = D.glideDecelStrafe;

    public static void setPursuitConstants(double new_hV, double new_hA, double new_hBr,
                                           double new_vV, double new_vA, double new_vBr,
                                           double new_rV, double new_rA, double new_rBr) {
        hV = new_hV; hA = new_hA; hBr = new_hBr;
        vV = new_vV; vA = new_vA; vBr = new_vBr;
        rV = new_rV; rA = new_rA; rBr = new_rBr;
    }

    public static void setTolerance(double new_toleranceXY,
                                    double new_toleranceR,
                                    double new_targetR,
                                    double new_targetT) {
        toleranceXY = new_toleranceXY;
        toleranceR = new_toleranceR;
        targetR = new_targetR;
        targetT = new_targetT;
    }

    public static PursuitParams fill(PursuitParams out) {
        if (out == null) return new PursuitParams();
        out.targetR = targetR; out.targetT = targetT;
        out.hV = hV; out.hA = hA; out.hBr = hBr;
        out.vV = vV; out.vA = vA; out.vBr = vBr;
        out.rV = rV; out.rA = rA; out.rBr = rBr;
        out.toleranceXY = toleranceXY; out.toleranceR = toleranceR;
        out.timeoutSec = timeoutSec;
        out.kalmanQ = kalmanQ; out.kalmanR = kalmanR;
        out.glideDecelFwd = glideDecelFwd; out.glideDecelStrafe = glideDecelStrafe;
        return out;
    }
}
