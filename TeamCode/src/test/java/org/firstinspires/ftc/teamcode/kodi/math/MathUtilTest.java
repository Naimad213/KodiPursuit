package org.firstinspires.ftc.teamcode.kodi.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Checks MathUtil angle wrapping, deadband and interpolation helpers, including NaN and infinite inputs. */
public class MathUtilTest {
    @Test
    public void angleHelpersHandleWrapAndNonFiniteInputs() {
        assertEquals(0.0, MathUtil.wrapAngleDeg(Double.NaN), 0.0);
        assertEquals(0.0, MathUtil.wrapAngleDeg(Double.POSITIVE_INFINITY), 0.0);
        assertEquals(0.0, MathUtil.wrapAngleRad(Double.NEGATIVE_INFINITY), 0.0);
        assertEquals(0.0, MathUtil.normalizeDeg360(Double.NaN), 0.0);
        assertEquals(0.0, MathUtil.normalizeDeg360(-0.0), 0.0);
        assertEquals(180.0, MathUtil.wrapAngleDeg(180.0), 1e-12);
        assertEquals(-170.0, MathUtil.wrapAngleDeg(190.0), 1e-12);
    }

    @Test
    public void deadbandGuardsNonFiniteInputsEvenAtFullThreshold() {
        assertEquals(0.0, MathUtil.deadband(Double.NaN, 1.0), 0.0);
        assertEquals(0.0, MathUtil.deadband(Double.NaN, 0.1), 0.0);
        assertEquals(0.0, MathUtil.deadband(Double.POSITIVE_INFINITY, 0.1), 0.0);
        assertEquals(0.0, MathUtil.deadband(0.05, 0.1), 0.0);
        assertEquals(0.5, MathUtil.deadband(0.55, 0.1), 1e-9);
    }

    @Test
    public void monotonicCubicInterpolationIsBoundedAndExactAtKnots() {
        double[] xs = {0.0, 1.0, 2.0, 3.0};
        double[] ys = {0.0, 0.2, 0.9, 1.0};
        double[] tangents = new double[xs.length];
        MathUtil.computeMonotonicCubicTangents(xs, ys, xs.length, tangents);
        for (int i = 0; i < xs.length; i++) {
            assertEquals(ys[i], MathUtil.interpolateMonotonicCubic(xs[i], xs, ys, tangents, xs.length), 1e-9);
        }
        double mid = MathUtil.interpolateMonotonicCubic(1.5, xs, ys, tangents, xs.length);
        assertTrue("expected monotonic midpoint in [0.2, 0.9], got " + mid, mid >= 0.2 && mid <= 0.9);
    }
}
