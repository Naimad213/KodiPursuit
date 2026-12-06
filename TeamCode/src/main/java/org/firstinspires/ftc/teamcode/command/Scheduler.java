package org.firstinspires.ftc.teamcode.command;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * Runs subsystems and {@link Command}s from one loop, deterministically and without allocating during a tick.
 * Call {@link #tick(double)} (or {@link #update()}, which measures dt itself) once per OpMode loop, from the
 * OpMode thread only.
 *
 * <p>Each tick has four stages: (1) the bulk-cache hook, (2) {@link Subsystem#readSensors} in registration
 * order, (3) triggers are polled, active commands run, default commands fill any subsystem nobody owns, then
 * {@link Subsystem#compute}, (4) the power-budget hook, then {@link Subsystem#writeActuators}.</p>
 *
 * <p>Commands claim subsystems through {@link Command#requirementsMask()}: scheduling a command interrupts any
 * running command that shares a subsystem with it, so two commands never fight over one mechanism. A command
 * scheduled from inside another command starts at once and first runs on the next tick. Tables are fixed
 * ({@value #MAX_SUBSYSTEMS} subsystems, {@value #MAX_ACTIVE_COMMANDS} active commands, {@value #MAX_TRIGGERS}
 * triggers); a command that does not fit is dropped and reported through {@link #getLastError()}.</p>
 *
 * <p>Nothing here throws at run time: a command, trigger or subsystem that throws is recorded in
 * {@link #getLastError()} / {@link #getErrorCount()}, a throwing command is cancelled, and everything else
 * keeps running.</p>
 */
public final class Scheduler {
    public static final int MAX_SUBSYSTEMS = 16;
    public static final int MAX_ACTIVE_COMMANDS = 32;
    public static final int MAX_TRIGGERS = 32;

    private final DoubleSupplier clock;
    private final Subsystem[] subsystems = new Subsystem[MAX_SUBSYSTEMS];
    private final Command[] defaultCommands = new Command[MAX_SUBSYSTEMS];
    private final Command[] activeCommands = new Command[MAX_ACTIVE_COMMANDS];
    private final int[] activeMasks = new int[MAX_ACTIVE_COMMANDS];
    private final Command[] snapshot = new Command[MAX_ACTIVE_COMMANDS];
    private final Trigger[] triggers = new Trigger[MAX_TRIGGERS];

    private int subsystemCount;
    private int activeCommandCount;
    private int triggerCount;
    private int claimedMask;
    private long tickCount;
    private double lastTime = Double.NaN;

    private Runnable bulkCacheHook;
    private DoubleConsumer powerBudgetHook;
    private Throwable lastError;
    private int errorCount;

    public Scheduler() {
        this(() -> System.nanoTime() * 1e-9);
    }

    public Scheduler(DoubleSupplier clock) {
        this.clock = clock;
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
        subsystems[subsystemCount++] = subsystem;
    }

    public void setDefaultCommand(Subsystem subsystem, Command defaultCommand) {
        registerSubsystem(subsystem);
        int id = subsystem.subsystemId();
        if (defaultCommand != null && (defaultCommand.requirementsMask() & (1 << id)) == 0) {
            throw new IllegalArgumentException("A default command must require its subsystem (id " + id
                    + "); wrap it with Commands.requiring(command, subsystem)");
        }
        defaultCommands[id] = defaultCommand;
    }

    public Trigger registerTrigger(Trigger trigger) {
        if (trigger == null) throw new IllegalArgumentException("Trigger must not be null");
        for (int i = 0; i < triggerCount; i++) if (triggers[i] == trigger) return trigger;
        if (triggerCount >= MAX_TRIGGERS) throw new IllegalStateException("Exceeded MAX_TRIGGERS (" + MAX_TRIGGERS + ")");
        triggers[triggerCount++] = trigger;
        return trigger;
    }

    public void setBulkCacheHook(Runnable bulkCacheHook) {
        this.bulkCacheHook = bulkCacheHook;
    }

    public void setPowerBudgetHook(DoubleConsumer powerBudgetHook) {
        this.powerBudgetHook = powerBudgetHook;
    }

    public void schedule(Command command) {
        if (command == null || isScheduled(command)) return;
        int mask = command.requirementsMask();
        boolean conflicts = (claimedMask & mask) != 0;
        if (!conflicts && activeCommandCount >= MAX_ACTIVE_COMMANDS) {
            recordError(new IllegalStateException("Scheduler is full (" + MAX_ACTIVE_COMMANDS + " active commands); command dropped"));
            return;
        }
        if (conflicts) {
            for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
                if (activeCommands[i] != null && (activeMasks[i] & mask) != 0) finish(i, true);
            }
        }
        int slot = freeSlot();
        if (slot < 0) {
            recordError(new IllegalStateException("Scheduler is full (" + MAX_ACTIVE_COMMANDS + " active commands); command dropped"));
            return;
        }
        activeCommands[slot] = command;
        activeMasks[slot] = mask;
        activeCommandCount++;
        claimedMask |= mask;
        try {
            command.start();
        } catch (RuntimeException ex) {
            recordError(ex);
            if (activeCommands[slot] == command) release(slot);
        }
    }

    public void cancel(Command command) {
        int slot = slotOf(command);
        if (slot >= 0) finish(slot, true);
    }

    public void cancelAll() {
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            if (activeCommands[i] != null) finish(i, true);
        }
    }

    public boolean isScheduled(Command command) {
        return slotOf(command) >= 0;
    }

    public boolean isIdle() {
        return activeCommandCount == 0;
    }

    public void update() {
        double now = clock.getAsDouble();
        double dt = Double.isNaN(lastTime) ? 0 : Math.max(0, now - lastTime);
        lastTime = now;
        tick(dt);
    }

    public void tick(double dtSeconds) {
        double dt = dtSeconds >= 0 ? dtSeconds : 0;

        if (bulkCacheHook != null) {
            try {
                bulkCacheHook.run();
            } catch (RuntimeException ex) {
                recordError(ex);
            }
        }

        for (int i = 0; i < subsystemCount; i++) {
            try {
                subsystems[i].readSensors(dt);
            } catch (RuntimeException ex) {
                recordError(ex);
            }
        }

        for (int i = 0; i < triggerCount; i++) triggers[i].poll(this);

        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) snapshot[i] = activeCommands[i];
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) {
            Command cmd = snapshot[i];
            snapshot[i] = null;
            if (cmd == null || activeCommands[i] != cmd) continue;
            step(i, cmd, dt);
        }

        for (int i = 0; i < subsystemCount; i++) {
            int id = subsystems[i].subsystemId();
            Command fallback = defaultCommands[id];
            if (fallback == null || (claimedMask & (1 << id)) != 0) continue;
            schedule(fallback);
            int slot = slotOf(fallback);
            if (slot >= 0) step(slot, fallback, dt);
        }

        for (int i = 0; i < subsystemCount; i++) {
            try {
                subsystems[i].compute(dt);
            } catch (RuntimeException ex) {
                recordError(ex);
            }
        }

        if (powerBudgetHook != null) {
            try {
                powerBudgetHook.accept(dt);
            } catch (RuntimeException ex) {
                recordError(ex);
            }
        }
        for (int i = 0; i < subsystemCount; i++) {
            try {
                subsystems[i].writeActuators();
            } catch (RuntimeException ex) {
                recordError(ex);
            }
        }

        tickCount++;
    }

    public void reset() {
        cancelAll();
        for (int i = 0; i < triggerCount; i++) {
            triggers[i].reset();
            triggers[i] = null;
        }
        for (int i = 0; i < MAX_SUBSYSTEMS; i++) {
            subsystems[i] = null;
            defaultCommands[i] = null;
        }
        subsystemCount = 0;
        triggerCount = 0;
        tickCount = 0L;
        lastTime = Double.NaN;
    }

    public int getSubsystemCount() {
        return subsystemCount;
    }

    public int getActiveCommandCount() {
        return activeCommandCount;
    }

    public int getTriggerCount() {
        return triggerCount;
    }

    public int getClaimedMask() {
        return claimedMask;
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

    void recordError(Throwable t) {
        lastError = t;
        errorCount++;
    }

    private void step(int slot, Command cmd, double dt) {
        boolean done;
        try {
            done = cmd.run(dt);
        } catch (RuntimeException ex) {
            recordError(ex);
            if (activeCommands[slot] == cmd) finish(slot, true);
            return;
        }
        if (done && activeCommands[slot] == cmd) finish(slot, false);
    }

    private void finish(int slot, boolean interrupted) {
        Command cmd = activeCommands[slot];
        release(slot);
        if (!interrupted) return;
        try {
            cmd.cancel();
        } catch (RuntimeException ex) {
            recordError(ex);
        }
    }

    private void release(int slot) {
        claimedMask &= ~activeMasks[slot];
        activeMasks[slot] = 0;
        activeCommands[slot] = null;
        activeCommandCount--;
    }

    private int slotOf(Command command) {
        if (command == null) return -1;
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) if (activeCommands[i] == command) return i;
        return -1;
    }

    private int freeSlot() {
        for (int i = 0; i < MAX_ACTIVE_COMMANDS; i++) if (activeCommands[i] == null) return i;
        return -1;
    }
}
