package com.kodivisualizer;

import java.util.ArrayList;
import java.util.List;

/**
 * A stand-in for the real KodiVisualizer class, with the same static methods, that only records its calls so the
 * bridge can be tested on a laptop. It lives in the test sources only.
 */
public final class KodiVisualizer {
    public static final List<String> calls = new ArrayList<>();
    public static volatile boolean failOnUpdate = false;

    private KodiVisualizer() {
    }

    public static void startAt(double xMm, double yMm, double headingDegrees) {
        calls.add("startAt " + xMm + " " + yMm + " " + headingDegrees);
    }

    public static void poseFromStart(double xMm, double yMm, double headingDegrees) {
        calls.add("pose " + xMm + " " + yMm + " " + headingDegrees);
    }

    public static void put(String key, Object value) {
        calls.add("put " + key + " " + value);
    }

    public static void update() {
        if (failOnUpdate) throw new IllegalStateException("boom");
        calls.add("update");
    }
}
