package org.firstinspires.ftc.teamcode.kodi.tuning;

import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.LocalizationDiagnosis;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/*
 * MOD LOG
 * - 2027-01-01 | bughunt-fixes | test | pinpointDefaultFrameIsDetectedAndExplained: hint now forwardIsX(false).
 */

/**
 * Checks the push-by-hand localization diagnosis for forward, right and turning moves, including a heading that wraps
 * through zero.
 */
public class LocalizationDiagnosisTest {
    @Test
    public void correctFrameIsAccepted() {
        assertTrue(LocalizationDiagnosis.forward(10, 300).ok);
        assertTrue(LocalizationDiagnosis.right(300, -12).ok);
        assertTrue(LocalizationDiagnosis.counterClockwise(10, 100).ok);
        assertTrue(LocalizationDiagnosis.counterClockwise(350, 80).ok);
    }

    @Test
    public void pinpointDefaultFrameIsDetectedAndExplained() {
        LocalizationDiagnosis.Result r = LocalizationDiagnosis.forward(300, 5);
        assertFalse(r.ok);
        assertTrue(r.message, r.message.contains(".forwardIsX(false) on pinpointConstants"));
    }

    @Test
    public void reversedEncoderIsDetected() {
        LocalizationDiagnosis.Result r = LocalizationDiagnosis.forward(0, -300);
        assertFalse(r.ok);
        assertTrue(r.message, r.message.contains("direction"));
        assertFalse(LocalizationDiagnosis.right(-300, 0).ok);
    }

    @Test
    public void swappedStrafeAxisIsDetected() {
        assertFalse(LocalizationDiagnosis.right(5, 300).ok);
    }

    @Test
    public void noMovementAndBadHeadingAreReported() {
        assertFalse(LocalizationDiagnosis.forward(0, 3).ok);
        assertFalse(LocalizationDiagnosis.forward(Double.NaN, Double.NaN).ok);
        assertFalse(LocalizationDiagnosis.counterClockwise(100, 10).ok);
        assertFalse(LocalizationDiagnosis.counterClockwise(10, 20).ok);
        assertFalse(LocalizationDiagnosis.counterClockwise(Double.NaN, Double.NaN).ok);
    }
}
