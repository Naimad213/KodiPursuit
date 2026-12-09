package org.firstinspires.ftc.teamcode.testutil;

import org.firstinspires.ftc.teamcode.util.PursuitParams;

/**
 * Tuned pursuit values for tests only. The library ships every value at 0 so an untuned robot cannot move, so the
 * controller and tuning tests build their parameters here (typical numbers for a mid-size mecanum robot).
 */
public final class TestParams {
    private TestParams() {
    }

    public static PursuitParams tuned() {
        PursuitParams p = new PursuitParams();
        p.targetR = 350;
        p.targetT = 1.5;
        p.hV = 0.7; p.hA = 1.0; p.hBr = 300.0;
        p.vV = 0.7; p.vA = 1.0; p.vBr = 300.0;
        p.rV = 0.3; p.rA = 0.5; p.rBr = 30.0;
        p.toleranceXY = 30.0;
        p.toleranceR = 3.0;
        p.timeoutSec = 10.0;
        p.kalmanQ = 0.1;
        p.kalmanR = 1.0;
        p.glideDecelFwd = 2000.0;
        p.glideDecelStrafe = 3000.0;
        return p;
    }
}
