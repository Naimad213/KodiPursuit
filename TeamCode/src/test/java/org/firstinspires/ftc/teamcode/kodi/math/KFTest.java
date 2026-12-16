package org.firstinspires.ftc.teamcode.kodi.math;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

/**
 * Checks the Kalman filter: it passes the measurement straight through when the measurement noise is 0, converges on
 * a step, smooths a noisy signal, picks up new noise values and a reset, and stays finite on long runs.
 */
public class KFTest {
    @Test
    public void zeroMeasurementNoisePassesTheMeasurementThrough() {
        KF kf = new KF(0.1, 0.0, 0.0);
        assertEquals(500, kf.update(500), 1e-9);
        assertEquals(-20, kf.update(-20), 1e-9);
    }

    @Test
    public void aStepIsFollowedAndSettlesOnTheNewValue() {
        KF kf = new KF(0.1, 1.0, 0.0);
        double first = kf.update(1000);
        assertTrue(first > 0 && first < 1000);
        double v = first;
        for (int i = 0; i < 200; i++) v = kf.update(1000);
        assertEquals(1000, v, 1.0);
    }

    @Test
    public void noiseIsReducedComparedWithTheRawSignal() {
        Random rng = new Random(7);
        KF kf = new KF(0.05, 4.0, 800);
        double rawSq = 0, filtSq = 0;
        int n = 2000;
        for (int i = 0; i < n; i++) {
            double noisy = 800 + rng.nextGaussian() * 40;
            double f = kf.update(noisy);
            if (i >= 100) {
                rawSq += (noisy - 800) * (noisy - 800);
                filtSq += (f - 800) * (f - 800);
            }
        }
        assertTrue("filtered error " + filtSq + " raw " + rawSq, filtSq < rawSq * 0.5);
    }

    @Test
    public void setNoiseChangesHowFastItFollows() {
        KF slow = new KF(0.01, 10.0, 0.0);
        KF fast = new KF(0.01, 10.0, 0.0);
        fast.setNoise(10.0, 0.01);
        double a = 0, b = 0;
        for (int i = 0; i < 5; i++) {
            a = slow.update(100);
            b = fast.update(100);
        }
        assertTrue(b > a);
        assertEquals(100, b, 1.0);
    }

    @Test
    public void resetRestartsFromTheGivenValue() {
        KF kf = new KF(0.1, 1.0, 0.0);
        for (int i = 0; i < 50; i++) kf.update(900);
        kf.reset(0);
        assertTrue(kf.update(0) < 1e-9);
    }

    @Test
    public void zeroProcessAndMeasurementNoiseDoesNotLatchNaN() {
        KF kf = new KF(0.0, 0.0, 0.0);
        assertEquals(42.0, kf.update(42.0), 1e-9);
        assertEquals(100.0, kf.update(100.0), 1e-9);
        assertTrue(Double.isFinite(kf.update(Double.NaN)));
        assertEquals(100.0, kf.update(Double.NaN), 1e-9);
    }

    @Test
    public void staysFiniteOnALongRun() {
        KF kf = new KF(0.1, 1.0, 0.0);
        double v = 0;
        for (int i = 0; i < 200_000; i++) v = kf.update(Math.sin(i * 0.01) * 1500);
        assertTrue(Double.isFinite(v));
    }
}
