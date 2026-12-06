package org.firstinspires.ftc.teamcode.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks the motion profiler on a fake clock: ramp, braking curve, bad inputs and reset.
 */
public class KodiPIDTest {
    private final double[] now = {0};

    private KodiPID pid(double a, double v, double br) {
        return new KodiPID(a, v, br, () -> now[0]);
    }

    @Test
    public void zeroBrakeDistanceNeverProducesNaN() {
        KodiPID p = pid(1, 0.7, 0);
        now[0] = 1;
        double out = p.getSpeed2(100);
        assertFalse(Double.isNaN(out));
        assertTrue(out > 0);
    }

    @Test
    public void garbageTuningIsClamped() {
        KodiPID p = pid(Double.NaN, Double.POSITIVE_INFINITY, Double.NaN);
        now[0] = 5;
        double out = p.getSpeed2(300);
        assertFalse(Double.isNaN(out));
        assertTrue(Math.abs(out) <= 1.0);
        p.updateCoef(-5, -1, -100);
        assertFalse(Double.isNaN(p.getSpeed2(300)));
    }

    @Test
    public void nonFiniteErrorIsTreatedAsZero() {
        KodiPID p = pid(1, 0.7, 300);
        now[0] = 1;
        assertEquals(0, p.getSpeed2(Double.NaN), 1e-12);
        assertFalse(Double.isNaN(p.getSpeed2(200)));
    }

    @Test
    public void accelerationRampsUpAndIsCappedAtMaxV() {
        KodiPID p = pid(1.0, 0.7, 300);
        now[0] = 0.0;
        double first = Math.abs(p.getSpeed2(2000));
        now[0] = 0.3;
        double mid = Math.abs(p.getSpeed2(2000));
        now[0] = 10;
        double late = Math.abs(p.getSpeed2(2000));
        assertTrue(first < mid && mid < late);
        assertEquals(0.7, late, 1e-9);
    }

    @Test
    public void brakesNearTheTargetAndKeepsSign() {
        KodiPID p = pid(10, 0.7, 300);
        now[0] = 10;
        for (int i = 0; i < 20; i++) p.getSpeed2(2);
        assertTrue(Math.abs(p.getSpeed2(2)) < 0.02);
        for (int i = 0; i < 20; i++) p.getSpeed2(-500);
        assertTrue(p.getSpeed2(-500) < 0);
    }

    @Test
    public void resetRestartsTheRampAndClearsTheFilter() {
        KodiPID p = pid(1.0, 0.7, 300);
        now[0] = 10;
        p.getSpeed2(1000);
        p.resetSpeed();
        assertEquals(0, p.getSpeed2(1000), 1e-12);
    }
}
