package org.firstinspires.ftc.teamcode.kodi.wrappers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.kodivisualizer.KodiVisualizer;

import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.concurrent.locks.LockSupport;

/**
 * Checks the visualiser bridge against a recording stand-in: it does nothing when the visualiser is not installed, it
 * forwards pose, speeds, status and update at most every 25 ms, it forwards the start pose, and it switches itself off
 * if the visualiser throws.
 */
public class VisualizerBridgeTest {
    private final MotionState motion = new MotionState(new Point(10, 20, 30), 3, 4, 0, 6, 8, new Point(10, 20, 30));

    @Before
    @After
    public void clear() {
        KodiVisualizer.calls.clear();
        KodiVisualizer.failOnUpdate = false;
    }

    @Test
    public void doesNothingWhenTheVisualizerIsNotInstalled() {
        VisualizerBridge bridge = new VisualizerBridge("no.such.Visualizer");
        assertFalse(bridge.isActive());
        bridge.startAt(1, 2, 3);
        bridge.send(new Point(1, 2, 3), motion, "RUNNING");
        assertTrue(KodiVisualizer.calls.isEmpty());
    }

    @Test
    public void forwardsPoseSpeedsStatusAndUpdate() {
        VisualizerBridge bridge = new VisualizerBridge();
        assertTrue(bridge.isActive());
        bridge.send(new Point(10, 20, 30), motion, "RUNNING");
        assertEquals("pose 10.0 20.0 30.0", KodiVisualizer.calls.get(0));
        assertTrue(KodiVisualizer.calls.contains("put rawSpeed 5.0"));
        assertTrue(KodiVisualizer.calls.contains("put filteredSpeed 10.0"));
        assertTrue(KodiVisualizer.calls.contains("put pathStatus RUNNING"));
        assertEquals("update", KodiVisualizer.calls.get(KodiVisualizer.calls.size() - 1));
    }

    @Test
    public void sendsAtMostEvery25Milliseconds() {
        VisualizerBridge bridge = new VisualizerBridge();
        bridge.send(new Point(1, 1, 1), motion, "RUNNING");
        int first = KodiVisualizer.calls.size();
        bridge.send(new Point(2, 2, 2), motion, "RUNNING");
        assertEquals(first, KodiVisualizer.calls.size());
        LockSupport.parkNanos(40_000_000L);
        bridge.send(new Point(3, 3, 3), motion, "RUNNING");
        assertTrue(KodiVisualizer.calls.size() > first);
    }

    @Test
    public void forwardsTheStartPose() {
        new VisualizerBridge().startAt(900, 300, 90);
        assertEquals("startAt 900.0 300.0 90.0", KodiVisualizer.calls.get(0));
    }

    @Test
    public void switchesItselfOffWhenTheVisualizerThrows() {
        VisualizerBridge bridge = new VisualizerBridge();
        KodiVisualizer.failOnUpdate = true;
        bridge.send(new Point(1, 1, 1), motion, "RUNNING");
        assertFalse(bridge.isActive());
        KodiVisualizer.calls.clear();
        bridge.send(new Point(2, 2, 2), motion, "RUNNING");
        assertTrue(KodiVisualizer.calls.isEmpty());
    }

    @Test
    public void tinyPoseAndSpeedValuesSnapToZeroWhileNormalValuesPassThrough() {
        Point tinyPose = new Point(-1e-6, 1e-8, -5e-9);
        MotionState tinyMotion = new MotionState(tinyPose, -1e-6, 1e-8, 0, 1e-8, -2e-6, tinyPose);
        new VisualizerBridge().send(tinyPose, tinyMotion, "IDLE");
        assertEquals("pose 0.0 0.0 0.0", KodiVisualizer.calls.get(0));
        assertTrue(KodiVisualizer.calls.contains("put rawSpeed 0.0"));
        assertTrue(KodiVisualizer.calls.contains("put filteredSpeed 0.0"));

        KodiVisualizer.calls.clear();
        Point normalPose = new Point(-0.001, 2.5, 90.0);
        MotionState normalMotion = new MotionState(normalPose, 3, 4, 0, 6, 8, normalPose);
        new VisualizerBridge().send(normalPose, normalMotion, "RUNNING");
        assertEquals("pose -0.001 2.5 90.0", KodiVisualizer.calls.get(0));
        assertTrue(KodiVisualizer.calls.contains("put rawSpeed 5.0"));
        assertTrue(KodiVisualizer.calls.contains("put filteredSpeed 10.0"));
    }
}
