package org.firstinspires.ftc.teamcode.kodi.tuning;

import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.GlideAdvice;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.List;

/**
 * Checks the plain-words hints produced from a glide calibration measurement.
 */
public class GlideAdviceTest {
    @Test
    public void goodPredictionNeedsNoChange() {
        List<String> a = GlideAdvice.advise("glideDecelFwd", 1000, 260, 250, 2000);
        assertEquals(1, a.size());
        assertTrue(a.get(0), a.get(0).contains("good") && a.get(0).contains("No change"));
    }

    @Test
    public void longerRealCoastSuggestsLowerDeceleration() {
        List<String> a = GlideAdvice.advise("glideDecelFwd", 1000, 310, 250, 2000);
        assertTrue(a.get(0), a.get(0).contains("set glideDecelFwd to 1610"));
        assertTrue(a.get(0), a.get(0).contains("now 2000"));
    }

    @Test
    public void shorterRealCoastSuggestsHigherDeceleration() {
        List<String> a = GlideAdvice.advise("glideDecelStrafe", 1000, 120, 167, 3000);
        assertTrue(a.get(0), a.get(0).contains("set glideDecelStrafe to 4170"));
    }

    @Test
    public void tooSlowToJudge() {
        List<String> a = GlideAdvice.advise("glideDecelFwd", 80, 20, 3, 2000);
        assertTrue(a.get(0), a.get(0).contains("Speed was only"));
        assertEquals(1, GlideAdvice.advise("glideDecelFwd", Double.NaN, 20, 3, 2000).size());
    }

    @Test
    public void almostNoCoastDoesNotDivideByZero() {
        List<String> a = GlideAdvice.advise("glideDecelFwd", 1000, 0, 250, 2000);
        assertTrue(a.get(0), a.get(0).contains("set glideDecelFwd to 100000"));
    }
}
