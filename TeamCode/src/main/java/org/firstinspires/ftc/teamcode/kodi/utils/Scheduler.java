package org.firstinspires.ftc.teamcode.kodi.utils;

import org.firstinspires.ftc.teamcode.kodi.interfaces.Subsystem;
import java.util.Arrays;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/*
 * MOD LOG
 * - 2027-01-01 | pre-release | pre-release | lastError/errorCount/reset (L28-L35, L125-L130): make error fields volatile for cross-thread reads.
 */

/**
 * Runs the robot's {@link Subsystem}s from one loop, deterministically and without allocating during a tick. Call
 * {@link #tick(double)} (or {@link #update()}, which measures dt itself) once per OpMode loop, from the OpMode thread
 * only. Each tick has four stages: (1) the bulk-cache hook, (2) {@link Subsystem#readSensors} of every subsystem,
 * (3) {@link Subsystem#compute} of every subsystem, (4) the power-budget hook, then {@link Subsystem#writeActuators}
 * of every subsystem. Subsystems are kept sorted by {@link Subsystem#subsystemId()}, so id 0 is the most important:
 * it is read, computed and written first. Ids must be unique and in [0, {@value #MAX_SUBSYSTEMS}); registering a
 * duplicate throws, registering the same object twice is ignored. Nothing thrown while ticking escapes: a failing
 * subsystem or hook is recorded in {@link #getLastError()} / {@link #getErrorCount()} and everything else keeps
 * running.
 */
public final class Scheduler {
    public static final int MAX_SUBSYSTEMS = 16;

    private final DoubleSupplier clock;
    private final Subsystem[] subsystems = new Subsystem[MAX_SUBSYSTEMS];
    private int subsystemCount;
    private Runnable bulkCacheHook;
    private DoubleConsumer powerBudgetHook;
    private double lastTime = Double.NaN;
    private long tickCount;
    private volatile Throwable lastError;
    private volatile int errorCount;

    public Scheduler() {
        this(() -> System.nanoTime() * 1e-9);
    }

    public Scheduler(DoubleSupplier clock) {
        this.clock = clock != null ? clock : () -> System.nanoTime() * 1e-9;
    }

    public void registerSubsystems(Subsystem... newSubsystems) {
        if (newSubsystems == null) return;
        for (Subsystem s : newSubsystems) registerSubsystem(s);
    }

    public void registerSubsystem(Subsystem subsystem) {
        if (subsystem == null) throw new IllegalArgumentException("Subsystem must not be null");
        int id = subsystem.subsystemId();
        if (id < 0 || id >= MAX_SUBSYSTEMS) {
            throw new IllegalArgumentException("Subsystem id must be in [0, " + (MAX_SUBSYSTEMS - 1) + "], got " + id);
        }
        for (int i = 0; i < subsystemCount; i++) {
            if (subsystems[i] == subsystem) return;
            if (subsystems[i].subsystemId() == id) {
                throw new IllegalArgumentException("Subsystem id " + id + " is already used by "
                        + subsystems[i].getClass().getSimpleName() + "; give each subsystem its own id");
            }
        }
        int at = subsystemCount;
        while (at > 0 && subsystems[at - 1].subsystemId() > id) {
            subsystems[at] = subsystems[at - 1];
            at--;
        }
        subsystems[at] = subsystem;
        subsystemCount++;
    }

    public void setBulkCacheHook(Runnable bulkCacheHook) {
        this.bulkCacheHook = bulkCacheHook;
    }

    public void setPowerBudgetHook(DoubleConsumer powerBudgetHook) {
        this.powerBudgetHook = powerBudgetHook;
    }

    public void update() {
        double now = clock.getAsDouble();
        double dt = Double.isNaN(lastTime) ? 0 : Math.max(0, now - lastTime);
        lastTime = now;
        tick(dt);
    }

    public void tick(double dtSeconds) {
        double dt = (Double.isFinite(dtSeconds) && dtSeconds >= 0) ? dtSeconds : 0;

        if (bulkCacheHook != null) {
            try {
                bulkCacheHook.run();
            } catch (Throwable ex) {
                recordError(ex);
            }
        }
        for (int i = 0; i < subsystemCount; i++) {
            try {
                subsystems[i].readSensors(dt);
            } catch (Throwable ex) {
                recordError(ex);
            }
        }
        for (int i = 0; i < subsystemCount; i++) {
            try {
                subsystems[i].compute(dt);
            } catch (Throwable ex) {
                recordError(ex);
            }
        }
        if (powerBudgetHook != null) {
            try {
                powerBudgetHook.accept(dt);
            } catch (Throwable ex) {
                recordError(ex);
            }
        }
        for (int i = 0; i < subsystemCount; i++) {
            try {
                subsystems[i].writeActuators();
            } catch (Throwable ex) {
                recordError(ex);
            }
        }
        tickCount++;
    }

    public void reset() {
        Arrays.fill(subsystems, null);
        subsystemCount = 0;
        tickCount = 0L;
        lastTime = Double.NaN;
        errorCount = 0;
        lastError = null;
        bulkCacheHook = null;
        powerBudgetHook = null;
    }

    public int getSubsystemCount() {
        return subsystemCount;
    }

    public long getTickCount() {
        return tickCount;
    }

    public Throwable getLastError() {
        return lastError;
    }

    public int getErrorCount() {
        return errorCount;
    }

    private void recordError(Throwable t) {
        lastError = t;
        errorCount++;
    }
}
