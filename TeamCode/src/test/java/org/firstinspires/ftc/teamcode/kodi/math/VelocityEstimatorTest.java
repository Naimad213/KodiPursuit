package org.firstinspires.ftc.teamcode.kodi.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks the pose-change velocity: the first call only sets the reference, a refresh divides displacement by elapsed
 * time, and calls that come too soon keep the last velocity without moving the reference (so a short displacement is
 * never divided by a long time).
 */
public class VelocityEstimatorTest {
    @Test
    public void firstCallOnlySetsTheReference() {
        VelocityEstimator v = new VelocityEstimator();
        assertTrue(v.update(1.0, 100, 200, 0));
        assertEquals(0, v.vx, 0);
        assertEquals(0, v.vy, 0);
        assertEquals(0, v.omega, 0);
    }

    @Test
    public void refreshDividesDisplacementByElapsedTime() {
        VelocityEstimator v = new VelocityEstimator();
        v.update(0.0, 0, 0, 0);
        assertTrue(v.update(0.010, 5, -2, 1));
        assertEquals(500, v.vx, 1e-9);
        assertEquals(-200, v.vy, 1e-9);
        assertEquals(100, v.omega, 1e-9);
    }

    @Test
    public void tooSoonKeepsTheVelocityAndTheReference() {
        VelocityEstimator v = new VelocityEstimator();
        v.update(0.0, 0, 0, 0);
        v.update(0.010, 10, 0, 0);
        assertEquals(1000, v.vx, 1e-9);

        assertFalse(v.update(0.0105, 10.5, 0, 0));
        assertEquals(1000, v.vx, 1e-9);

        // 20 ms after the reference (t = 0.010) the robot is 20 mm further: 1000 mm/s, not 20 mm / 10 ms = 2000
        // and not 9.5 mm / 20 ms = 475 (which is what a moved time reference with a stale pose reference would give).
        assertTrue(v.update(0.030, 30, 0, 0));
        assertEquals(1000, v.vx, 1e-9);
    }

    @Test
    public void headingRateUsesTheShortWayAcrossZero() {
        VelocityEstimator v = new VelocityEstimator();
        v.update(0.0, 0, 0, 359);
        v.update(0.010, 0, 0, 1);
        assertEquals(200, v.omega, 1e-9);
    }

    @Test
    public void resetForgetsTheReference() {
        VelocityEstimator v = new VelocityEstimator();
        v.update(0.0, 0, 0, 0);
        v.update(0.010, 10, 0, 0);
        v.reset();
        assertEquals(0, v.vx, 0);
        assertTrue(v.update(5.0, 900, 900, 0));
        assertEquals(0, v.vx, 0);
    }

    @Test
    public void nonFiniteInputsNeverLatchOrPoisonReference() {
        VelocityEstimator v = new VelocityEstimator();
        assertFalse(v.update(Double.NaN, 0, 0, 0));
        assertFalse(v.update(0.0, Double.POSITIVE_INFINITY, 0, 0));
        assertTrue(v.update(0.0, 0, 0, 0));
        assertFalse(v.update(0.010, Double.NaN, 0, 0));
        assertTrue(v.update(0.020, 20, 0, 0));
        assertEquals(1000, v.vx, 1e-9);
    }
}
