package org.firstinspires.ftc.teamcode.kodi.utils;

import org.firstinspires.ftc.teamcode.kodi.interfaces.Subsystem;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Checks the subsystem scheduler: the four-stage tick order, subsystems sorted by id (id 0 first), duplicate and
 * out-of-range ids, both hooks, error isolation, the self-measured dt, reset, and that a steady-state tick does not
 * allocate.
 */
public class SchedulerTest {
    private final List<String> log = new ArrayList<>();
    private final Scheduler s = new Scheduler();

    private final class Probe implements Subsystem {
        private final int id;
        private final String name;
        boolean recording = true;

        Probe(int id, String name) {
            this.id = id;
            this.name = name;
        }

        @Override public int subsystemId() { return id; }
        @Override public void readSensors(double dt) { if (recording) log.add(name + ":read"); }
        @Override public void compute(double dt) { if (recording) log.add(name + ":compute"); }
        @Override public void writeActuators() { if (recording) log.add(name + ":write"); }
    }

    @Test
    public void aTickRunsFourStagesInOrderWithLowestIdFirst() {
        Probe a = new Probe(2, "a"), b = new Probe(0, "b");
        s.registerSubsystems(a, b);
        s.setBulkCacheHook(() -> log.add("bulk"));
        s.setPowerBudgetHook(dt -> log.add("budget"));

        s.tick(0.01);

        assertEquals("[bulk, b:read, a:read, b:compute, a:compute, budget, b:write, a:write]", log.toString());
        assertEquals(1, s.getTickCount());
    }

    @Test
    public void registrationOrderDoesNotMatterOnlyTheId() {
        Probe c = new Probe(5, "c"), a = new Probe(1, "a"), b = new Probe(3, "b");
        s.registerSubsystem(c);
        s.registerSubsystem(a);
        s.registerSubsystem(b);
        s.tick(0.01);
        assertEquals("[a:read, b:read, c:read, a:compute, b:compute, c:compute, a:write, b:write, c:write]", log.toString());
    }

    @Test
    public void registeringTheSameObjectTwiceIsIgnored() {
        Probe a = new Probe(0, "a");
        s.registerSubsystem(a);
        s.registerSubsystem(a);
        assertEquals(1, s.getSubsystemCount());
    }

    @Test(expected = IllegalArgumentException.class)
    public void twoSubsystemsWithTheSameIdAreRejected() {
        s.registerSubsystem(new Probe(1, "a"));
        s.registerSubsystem(new Probe(1, "b"));
    }

    @Test(expected = IllegalArgumentException.class)
    public void anIdOutsideTheTableIsRejected() {
        s.registerSubsystem(new Probe(Scheduler.MAX_SUBSYSTEMS, "a"));
    }

    @Test(expected = IllegalArgumentException.class)
    public void aNullSubsystemIsRejected() {
        s.registerSubsystem(null);
    }

    @Test
    public void aThrowingSubsystemIsIsolatedAndTheOthersKeepRunning() {
        s.registerSubsystem(new Subsystem() {
            @Override public int subsystemId() { return 0; }
            @Override public void compute(double dt) { throw new IllegalStateException("boom"); }
        });
        s.registerSubsystem(new Probe(1, "ok"));
        s.setBulkCacheHook(() -> { throw new IllegalStateException("hook"); });
        s.tick(0.01);
        assertEquals(2, s.getErrorCount());
        assertNotNull(s.getLastError());
        assertTrue(log.contains("ok:write"));
    }

    @Test
    public void updateMeasuresDtFromItsClock() {
        double[] now = {10.0};
        Scheduler timed = new Scheduler(() -> now[0]);
        double[] seen = {-1, -1};
        timed.registerSubsystem(new Subsystem() {
            @Override public int subsystemId() { return 0; }
            @Override public void compute(double dt) { seen[0] = seen[1]; seen[1] = dt; }
        });
        timed.update();
        now[0] = 10.02;
        timed.update();
        assertEquals(0.0, seen[0] == -1 ? 0.0 : seen[0], 1e-9);
        assertEquals(0.02, seen[1], 1e-9);
    }

    @Test
    public void aNegativeDtIsTreatedAsZero() {
        double[] seen = {-1};
        s.registerSubsystem(new Subsystem() {
            @Override public int subsystemId() { return 0; }
            @Override public void compute(double dt) { seen[0] = dt; }
        });
        s.tick(-5);
        assertEquals(0.0, seen[0], 0);
    }

    @Test
    public void anErrorThrownByASubsystemIsIsolatedToo() {
        s.registerSubsystem(new Subsystem() {
            @Override public int subsystemId() { return 0; }
            @Override public void writeActuators() { throw new AssertionError("fatal-ish"); }
        });
        s.registerSubsystem(new Probe(1, "ok"));
        s.tick(0.01);
        assertEquals(1, s.getErrorCount());
        assertTrue(s.getLastError() instanceof AssertionError);
        assertTrue(log.contains("ok:write"));
    }

    @Test
    public void aNonFiniteDtIsTreatedAsZero() {
        double[] seen = {-1};
        s.registerSubsystem(new Subsystem() {
            @Override public int subsystemId() { return 0; }
            @Override public void compute(double dt) { seen[0] = dt; }
        });
        s.tick(Double.POSITIVE_INFINITY);
        assertEquals(0.0, seen[0], 0);
        s.tick(Double.NaN);
        assertEquals(0.0, seen[0], 0);
    }

    @Test
    public void resetForgetsEverything() {
        s.registerSubsystem(new Probe(0, "a"));
        s.tick(0.01);
        s.reset();
        assertEquals(0, s.getSubsystemCount());
        assertEquals(0, s.getTickCount());
        s.registerSubsystem(new Probe(0, "again"));
        assertEquals(1, s.getSubsystemCount());
    }

    @Test
    public void aSteadyStateTickDoesNotAllocate() {
        assumeTrue(Allocations.supported());
        Probe a = new Probe(0, "a"), b = new Probe(1, "b");
        a.recording = false;
        b.recording = false;
        s.registerSubsystems(a, b);
        s.setBulkCacheHook(() -> { });
        s.setPowerBudgetHook(dt -> { });
        for (int i = 0; i < 20_000; i++) s.tick(0.01);

        long before = Allocations.currentThreadBytes();
        for (int i = 0; i < 20_000; i++) s.tick(0.01);
        long grown = Allocations.currentThreadBytes() - before;
        assertTrue("allocated " + grown + " bytes over 20000 ticks", grown < 20_000);
    }
}
