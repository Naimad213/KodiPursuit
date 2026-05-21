package org.firstinspires.ftc.teamcode.util; // Pachetul librăriei tale

import com.acmerobotics.dashboard.config.Config;

@Config
public class KodiConfig {
    /// COEFICIENT TICK PER MM
    public static double TICKS_TO_CM_GOBILDA = 0.005;

    /// CONSTANTE PURSUIT
    public static double targetR = 35;
    public static double targetT = 1.5; // MEREU MAI MARE CA 1.5

    /// COEFICIENȚI MOTION PROFILER
    public static double hV = 0.7, hA = 1.0, hBr = 30.0;
    public static double vV = 0.7, vA = 1.0, vBr = 30.0;
    public static double rV = 0.3, rA = 0.5, rBr = 30.0;

    /// TOLERANTE
    public static double toleranceXY = 3.0;
    public static double toleranceR = 3.0;


    public static double readingTime = 0.0001;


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
}