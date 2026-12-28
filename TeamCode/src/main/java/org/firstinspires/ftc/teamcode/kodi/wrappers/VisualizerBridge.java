package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;

import java.lang.reflect.Method;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | snap/send (L54-L87): snap pose and speeds under 1e-5 to 0.0 before visualizer send.
 */

/**
 * Feeds KodiVisualizer from inside the robot so a team writes no visualiser code. It looks the visualiser class up by
 * name once (reflection, so KodiPursuit has no dependency on it); when the visualiser is not installed every call does
 * nothing. At most every 25 ms it sends the pose from the start (millimetres, degrees), the raw and filtered speed and
 * the path status, then calls the visualiser's {@code update()}, which also lets the robot code see values edited in the
 * browser. {@code startAt} tells the visualiser where on the field the robot starts. Any failure turns the bridge off
 * instead of reaching the robot's loop.
 */
final class VisualizerBridge {
    static final String CLASS_NAME = "com.kodivisualizer.KodiVisualizer";
    private static final long PERIOD_NS = 25_000_000L;

    private final Method poseFromStart;
    private final Method startAtMethod;
    private final Method put;
    private final Method update;
    private boolean active;
    private long lastNs = System.nanoTime() - PERIOD_NS;

    VisualizerBridge() {
        this(CLASS_NAME);
    }

    VisualizerBridge(String className) {
        Method pose = null, start = null, putMethod = null, updateMethod = null;
        try {
            Class<?> type = Class.forName(className);
            pose = type.getMethod("poseFromStart", double.class, double.class, double.class);
            start = type.getMethod("startAt", double.class, double.class, double.class);
            putMethod = type.getMethod("put", String.class, Object.class);
            updateMethod = type.getMethod("update");
        } catch (Throwable absent) {
            pose = null;
        }
        poseFromStart = pose;
        startAtMethod = start;
        put = putMethod;
        update = updateMethod;
        active = pose != null;
    }

    private static double snap(double v) {
        return Math.abs(v) < 1e-5 ? 0.0 : v;
    }

    boolean isActive() {
        return active;
    }

    void startAt(double xMm, double yMm, double headingDegrees) {
        if (!active) return;
        try {
            startAtMethod.invoke(null, xMm, yMm, headingDegrees);
        } catch (Throwable e) {
            active = false;
        }
    }

    void send(Point pose, MotionState motion, String status) {
        if (!active) return;
        long now = System.nanoTime();
        if (now - lastNs < PERIOD_NS) return;
        lastNs = now;
        try {
            if (pose != null && pose.isFinite()) poseFromStart.invoke(null, snap(pose.x), snap(pose.y), snap(pose.theta));
            if (motion != null) {
                put.invoke(null, "rawSpeed", snap(Math.hypot(motion.vx, motion.vy)));
                put.invoke(null, "filteredSpeed", snap(motion.speed()));
            }
            if (status != null) put.invoke(null, "pathStatus", status);
            update.invoke(null);
        } catch (Throwable e) {
            active = false;
        }
    }
}
