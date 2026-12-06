package org.firstinspires.ftc.teamcode.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks the velocity low-pass filter, the per-axis glide prediction at any heading, its bad-input guards and the
 * Pinpoint frame conversion.
 */
public class MotionMathTest {
    private static final double FWD = 2000, STR = 3000;

    @Test
    public void lowPassAlphaOneIsPassThrough() {
        assertEquals(500, MotionMath.lowPass(100, 500, 1.0), 1e-12);
    }

    @Test
    public void lowPassAlphaZeroMeansNoFiltering() {
        assertEquals(500, MotionMath.lowPass(100, 500, 0.0), 1e-12);
        assertEquals(500, MotionMath.lowPass(100, 500, -1.0), 1e-12);
    }

    @Test
    public void glideWithZeroDecelDoesNotBlowUp() {
        double[] out = new double[2];
        MotionMath.glide(0, 0, 0, 800, 800, 0.0, 0.0, out);
        assertTrue(Double.isFinite(out[0]) && Double.isFinite(out[1]));
    }

    @Test
    public void lowPassStepResponseConverges() {
        double v = 0;
        double first = MotionMath.lowPass(v, 1000, 0.8);
        assertEquals(800, first, 1e-9);
        for (int i = 0; i < 20; i++) v = MotionMath.lowPass(v, 1000, 0.8);
        assertEquals(1000, v, 1e-6);
    }

    @Test
    public void lowPassTreatsBadInputAsZero() {
        assertEquals(200, MotionMath.lowPass(1000, Double.NaN, 0.8), 1e-9);
        assertEquals(0, MotionMath.lowPass(Double.NaN, Double.POSITIVE_INFINITY, 0.8), 1e-12);
        assertEquals(500, MotionMath.lowPass(100, 500, Double.NaN), 1e-12);
    }

    @Test
    public void forwardGlideAtHeading0GoesPlusY() {
        double[] o = new double[2];
        MotionMath.glide(10, 20, 0, 0, 1000, FWD, STR, o);
        assertEquals(10, o[0], 1e-9);
        assertEquals(20 + 1000.0 * 1000.0 / (2 * FWD), o[1], 1e-9);
    }

    @Test
    public void forwardGlideAtHeading90GoesTowardsMinusX() {
        double[] o = new double[2];
        MotionMath.glide(0, 0, 90, -1000, 0, FWD, STR, o);
        assertEquals(-250, o[0], 1e-9);
        assertEquals(0, o[1], 1e-9);
    }

    @Test
    public void sidewaysUsesTheSidewaysDeceleration() {
        double[] o = new double[2];
        MotionMath.glide(0, 0, 0, 1000, 0, FWD, STR, o);
        assertEquals(1000.0 * 1000.0 / (2 * STR), o[0], 1e-9);
        assertEquals(0, o[1], 1e-9);
    }

    @Test
    public void negativeSpeedGlidesTheOtherWay() {
        double[] o = new double[2];
        MotionMath.glide(0, 0, 0, 0, -1000, FWD, STR, o);
        assertEquals(-250, o[1], 1e-9);
    }

    @Test
    public void standingStillPredictsThePose() {
        double[] o = new double[2];
        MotionMath.glide(123, -45, 77, 0, 0, FWD, STR, o);
        assertEquals(123, o[0], 1e-12);
        assertEquals(-45, o[1], 1e-12);
    }

    @Test
    public void motionAlongOneRobotAxisKeepsItsDirectionAtAnyHeading() {
        double[] o = new double[2];
        double h = 30, hr = Math.toRadians(h);
        MotionMath.glide(0, 0, h, -1000 * Math.sin(hr), 1000 * Math.cos(hr), 2500, 3000, o);
        assertEquals(1000.0 * 1000.0 / (2 * 2500), Math.hypot(o[0], o[1]), 1e-6);
        assertEquals(Math.atan2(Math.cos(hr), -Math.sin(hr)), Math.atan2(o[1], o[0]), 1e-9);
    }

    @Test
    public void axesGlideIndependentlyInTheRobotFrame() {
        double[] o = new double[2], r = new double[2], expected = new double[2];
        double h = 30, vx = 600, vy = 800;
        MotionMath.glide(0, 0, h, vx, vy, 2000, 3000, o);
        PursuitMath.fieldToRobot(vx, vy, h, r);
        PursuitMath.robotToField(r[0] * r[0] / (2 * 3000), r[1] * r[1] / (2 * 2000), h, expected);
        assertEquals(expected[0], o[0], 1e-9);
        assertEquals(expected[1], o[1], 1e-9);
    }

    @Test
    public void glideIsCappedAndBadInputIsIgnored() {
        double[] o = new double[2];
        MotionMath.glide(0, 0, 0, 0, 100000, FWD, STR, o);
        assertEquals(MotionMath.MAX_GLIDE_MM, o[1], 1e-9);
        MotionMath.glide(5, 6, Double.NaN, Double.NaN, Double.NaN, FWD, STR, o);
        assertEquals(5, o[0], 1e-12);
        assertEquals(6, o[1], 1e-12);
        MotionMath.glide(0, 0, 0, 0, 1000, Double.NaN, STR, o);
        assertEquals(0, o[1], 1e-12);
    }

    @Test
    public void predictionMatchesASimulatedConstantDecelerationCoast() {
        double v = 1300, a = 2000, dt = 1e-4, pos = 0;
        while (v > 0) {
            pos += v * dt;
            v -= a * dt;
        }
        double[] o = new double[2];
        MotionMath.glide(0, 0, 0, 0, 1300, a, STR, o);
        assertEquals(pos, o[1], 1.0);
    }

    @Test
    public void robotToFieldInvertsFieldToRobot() {
        double[] r = new double[2], f = new double[2];
        for (double h = -180; h <= 360; h += 37) {
            PursuitMath.fieldToRobot(300, -120, h, r);
            PursuitMath.robotToField(r[0], r[1], h, f);
            assertEquals(300, f[0], 1e-9);
            assertEquals(-120, f[1], 1e-9);
        }
    }

    @Test
    public void robotToFieldMatchesOdometryFrame() {
        double[] p = {0, 0}, f = new double[2];
        OdometryMath.integrate(p, 100, 40, 25, 25);
        PursuitMath.robotToField(40, 100, 25, f);
        assertEquals(p[0], f[0], 1e-9);
        assertEquals(p[1], f[1], 1e-9);
    }

    @Test
    public void pinpointConversionAppliesToPositionsAndVelocitiesAlike() {
        double[] o = new double[2];
        MotionMath.fieldFromPinpoint(300, 50, false, o);
        assertEquals(300, o[0], 1e-12);
        assertEquals(50, o[1], 1e-12);
        MotionMath.fieldFromPinpoint(300, 50, true, o);
        assertEquals(-50, o[0], 1e-12);
        assertEquals(300, o[1], 1e-12);
        MotionMath.fieldFromPinpoint(800, 0, true, o);
        assertTrue(o[1] > 0 && Math.abs(o[0]) < 1e-12);
    }
}
