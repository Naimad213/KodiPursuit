package org.firstinspires.ftc.teamcode.tuning;

import java.util.ArrayList;
import java.util.List;

/**
 * Turns one glide measurement into a plain-words hint about {@code glideDecelFwd} or {@code glideDecelStrafe}: below a
 * minimum speed the coast is too short to judge, a prediction within a tolerance of the real coast distance is called
 * good, and otherwise it suggests the new deceleration. Pure, so it is unit tested.
 */
public final class GlideAdvice {
    private GlideAdvice() {
    }

    public static final double MIN_SPEED = 200.0;

    public static final double TOLERANCE = 0.15;

    private static final double MIN_ACTUAL_MM = 5.0;

    public static List<String> advise(String setting, double speedMmS, double actualMm, double predictedMm,
                                      double currentDecel) {
        List<String> out = new ArrayList<>();
        if (!(speedMmS >= MIN_SPEED)) {
            out.add(String.format("Speed was only %.0f mm/s at the cut (need %.0f). Check the localization, then run again.",
                    Double.isFinite(speedMmS) ? speedMmS : 0.0, MIN_SPEED));
            return out;
        }
        double actual = Math.max(MIN_ACTUAL_MM, Math.abs(actualMm));
        double predicted = Math.abs(predictedMm);
        double suggested = Math.round(speedMmS * speedMmS / (2.0 * actual) / 10.0) * 10.0;

        if (Math.abs(predicted - actual) <= TOLERANCE * actual) {
            out.add(String.format("%s is good: coasted %.0f mm, predicted %.0f mm. No change.", setting, actual, predicted));
        } else {
            out.add(String.format("Coasted %.0f mm but %s predicted %.0f mm: set %s to %.0f (now %.0f).",
                    actual, setting, predicted, setting, suggested, currentDecel));
        }
        return out;
    }
}
