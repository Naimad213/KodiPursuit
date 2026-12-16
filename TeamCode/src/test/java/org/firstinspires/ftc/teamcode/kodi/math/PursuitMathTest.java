package org.firstinspires.ftc.teamcode.kodi.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks the lookahead point (including vertical segments and bad values), the mecanum mix and the field-to-robot
 * rotations.
 */
public class PursuitMathTest {
    private static final double EPS = 1e-6;

    private double[] follow(double ax, double ay, double bx, double by, double rx, double ry) {
        double[] out = new double[2];
        PursuitMath.followPoint(ax, ay, bx, by, rx, ry, 350, 1.5, out);
        return out;
    }

    @Test
    public void horizontalSegmentLooksAheadAlongX() {
        double[] f = follow(0, 0, 2000, 0, 100, 0);
        assertEquals(450, f[0], EPS);
        assertEquals(0, f[1], EPS);
    }

    @Test
    public void verticalSegmentWorks() {
        double[] f = follow(0, 0, 0, 2000, 0, 200);
        assertEquals(0, f[0], EPS);
        assertEquals(550, f[1], EPS);
    }

    @Test
    public void verticalSegmentPullsBackWhenOffTheLine() {
        double[] f = follow(0, 0, 0, 2000, 100, 200);
        assertEquals(0, f[0], EPS);
        assertEquals(700, f[1], EPS);
    }

    @Test
    public void diagonalSegmentStaysOnTheLine() {
        double[] f = follow(0, 0, 2000, 2000, 500, 500);
        assertEquals(f[0], f[1], EPS);
        assertEquals(500 + 350 / Math.sqrt(2), f[0], 1e-6);
    }

    @Test
    public void returnsTargetWhenClose() {
        double[] f = follow(0, 0, 1000, 0, 800, 0);
        assertEquals(1000, f[0], EPS);
        assertEquals(0, f[1], EPS);
    }

    @Test
    public void returnsTargetWhenLookaheadOvershoots() {
        double[] f = follow(0, 0, 1000, 0, 500, 0);
        assertEquals(850, f[0], EPS);
        f = follow(0, 0, 1000, 0, 700, 0);
        assertEquals(1000, f[0], EPS);
    }

    @Test
    public void zeroLengthSegmentDoesNotProduceNaN() {
        double[] f = follow(500, 500, 500, 500, 0, 0);
        assertEquals(500, f[0], EPS);
        assertEquals(500, f[1], EPS);
    }

    @Test
    public void robotBeyondTheTargetStillAimsAtTheTarget() {
        double[] f = follow(0, 0, 1000, 0, 1500, 0);
        assertEquals(1000, f[0], EPS);
    }

    @Test
    public void mecanumMixNormalisesAndKeepsDirections() {
        double[] w = new double[4];
        PursuitMath.mecanumMix(0, 1, 0, w);
        assertEquals(1, w[0], EPS); assertEquals(1, w[1], EPS);
        assertEquals(1, w[2], EPS); assertEquals(1, w[3], EPS);

        PursuitMath.mecanumMix(1, 0, 0, w);
        assertEquals(1, w[0], EPS); assertEquals(-1, w[1], EPS);
        assertEquals(-1, w[2], EPS); assertEquals(1, w[3], EPS);

        PursuitMath.mecanumMix(0, 0, 1, w);
        assertEquals(1, w[0], EPS); assertEquals(-1, w[2], EPS);

        PursuitMath.mecanumMix(1, 1, 1, w);
        double max = 0;
        for (double v : w) max = Math.max(max, Math.abs(v));
        assertEquals(1.0, max, EPS);
    }

    @Test
    public void fieldToRobotRotatesByMinusHeading() {
        double[] r = new double[2];
        PursuitMath.fieldToRobot(0, 1, 0, r);
        assertEquals(0, r[0], EPS); assertEquals(1, r[1], EPS);

        PursuitMath.fieldToRobot(0, 1, 90, r);
        assertEquals(1, r[0], EPS); assertEquals(0, r[1], 1e-9);
    }

    @Test
    public void matchesChassisSpeedsRotation() {
        ChassisSpeeds f = ChassisSpeeds.of(300, 200, 0), r = new ChassisSpeeds();
        f.fieldToRobotInto(Math.toRadians(35), r);
        double[] out = new double[2];
        PursuitMath.fieldToRobot(300, 200, 35, out);
        assertEquals(r.vx, out[0], 1e-9);
        assertEquals(r.vy, out[1], 1e-9);
    }

    @Test
    public void angleHelpers() {
        assertEquals(-170, MathUtil.angleDiffDeg(10, 180), EPS);
        assertEquals(20, MathUtil.angleDiffDeg(10, 350), EPS);
        assertEquals(0, MathUtil.normalizeDeg360(360), EPS);
        assertEquals(350, MathUtil.normalizeDeg360(-10), EPS);
        assertTrue(MathUtil.normalizeDeg360(-1e-20) < 360);
    }

    @Test
    public void badLookaheadValuesStillAimAhead() {
        double[] out = new double[2];
        double[][] bad = {{-50, -2}, {Double.NaN, Double.NaN}, {0, 0}};
        for (double[] b : bad) {
            PursuitMath.followPoint(0, 0, 1000, 0, 100, 0, b[0], b[1], out);
            org.junit.Assert.assertTrue("x=" + out[0], out[0] > 100);
            org.junit.Assert.assertEquals(0, out[1], 1e-9);
        }
    }
}
