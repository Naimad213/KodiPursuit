package org.firstinspires.ftc.teamcode.kodi.tuning;

import org.firstinspires.ftc.teamcode.kodi.utils.TestParams;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.PathMetrics;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.TuningAdvice;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.List;

/**
 * Checks path metrics (overshoot, drift, heading overshoot, final heading error) and the tuning advice they produce.
 */
public class TuningTest {
    private final PursuitParams p = TestParams.tuned();

    @Test
    public void metricsMeasureOvershootAndDrift() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 0), 1000, 0, Double.NaN);
        m.record(new Point(500, 40, 0), 0.5);
        m.record(new Point(1100, -10, 0), 1.5);
        m.record(new Point(1000, 0, 0), 2.0);
        assertEquals(100, m.getMaxOvershootMm(), 1e-9);
        assertEquals(40, m.getMaxCrossTrackMm(), 1e-9);
        assertEquals(1.5, m.getDurationSec(), 1e-9);
        assertEquals(0, m.getFinalErrorMm(1000, 0), 1e-9);
    }

    @Test
    public void metricsHandleHeadingAcrossZero() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 350), 0, 0, 80);
        assertEquals(90, m.getTurnDeg(), 1e-9);
        m.record(new Point(0, 0, 40), 0);
        m.record(new Point(0, 0, 105), 1);
        assertEquals(25, m.getMaxHeadingOvershootDeg(), 1e-9);
    }

    @Test
    public void metricsDoNotBlowUpOnZeroLength() {
        PathMetrics m = new PathMetrics(new Point(5, 5, 0), 5, 5, Double.NaN);
        m.record(new Point(10, 10, 0), 0);
        assertEquals(0, m.getMaxOvershootMm(), 0);
    }

    @Test
    public void adviceNamesTheRightAxisParameters() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 0), 0, 1000, Double.NaN);
        m.record(new Point(0, 1200, 0), 1);
        List<String> forward = TuningAdvice.advise(TuningAdvice.Kind.FORWARD, PathStatus.FINISHED, m, p);
        assertTrue(forward.get(0), forward.get(0).contains("vBr"));
        List<String> strafe = TuningAdvice.advise(TuningAdvice.Kind.STRAFE, PathStatus.FINISHED, m, p);
        assertTrue(strafe.get(0), strafe.get(0).contains("hBr"));
    }

    @Test
    public void adviceExplainsFailuresAndPraisesGoodRuns() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 0), 1000, 0, Double.NaN);
        assertTrue(TuningAdvice.advise(TuningAdvice.Kind.FORWARD, PathStatus.TIMED_OUT, m, p).get(0).contains("TIMED OUT"));
        assertTrue(TuningAdvice.advise(TuningAdvice.Kind.FORWARD, PathStatus.LOCALIZATION_LOST, m, p).get(0).contains("LOCALIZATION"));
        m.record(new Point(1000, 5, 0), 1.0);
        assertTrue(TuningAdvice.advise(TuningAdvice.Kind.FORWARD, PathStatus.FINISHED, m, p).get(0).contains("Looks good"));
        assertTrue(TuningAdvice.advise(TuningAdvice.Kind.FORWARD, PathStatus.NOT_TUNED, m, p).get(0).contains("NOT TUNED"));
    }

    @Test
    public void nonFinitePoseDoesNotPoisonMetrics() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 0), 1000, 0, Double.NaN);
        m.record(new Point(1050, 10, 0), 1.0);
        m.record(new Point(Double.NaN, 0, 0), 1.5);
        assertEquals(50, m.getMaxOvershootMm(), 1e-9);
        assertEquals(10, m.getMaxCrossTrackMm(), 1e-9);
    }

    @Test
    public void headingAdvice() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 0), 0, 0, 90);
        m.record(new Point(0, 0, 110), 1);
        assertTrue(TuningAdvice.advise(TuningAdvice.Kind.HEADING, PathStatus.FINISHED, m, p).get(0).contains("rBr"));
    }

    @Test
    public void finalHeadingErrorWrapsAndIgnoresAKeptHeading() {
        PathMetrics m = new PathMetrics(new Point(0, 0, 350), 0, 0, 10);
        assertEquals(20, m.getFinalHeadingErrorDeg(10), 1e-9);
        m.record(new Point(0, 0, 355), 1);
        assertEquals(15, m.getFinalHeadingErrorDeg(10), 1e-9);
        assertEquals(5, m.getFinalHeadingErrorDeg(0), 1e-9);
        m.record(new Point(0, 0, Double.NaN), 2);
        assertEquals(15, m.getFinalHeadingErrorDeg(10), 1e-9);
        assertTrue(Double.isNaN(m.getFinalHeadingErrorDeg(Double.NaN)));
    }
}
