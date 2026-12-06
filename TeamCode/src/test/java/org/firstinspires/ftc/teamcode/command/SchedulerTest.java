package org.firstinspires.ftc.teamcode.command;

import static org.firstinspires.ftc.teamcode.command.Commands.requiring;
import static org.firstinspires.ftc.teamcode.command.Commands.run;
import static org.firstinspires.ftc.teamcode.command.Commands.runOnce;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.testutil.Allocations;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Checks the 4-stage tick order, requirement preemption, default commands, triggers, hooks, table limits,
 * error isolation and that a steady-state tick does not allocate.
 */
public class SchedulerTest {
    private final List<String> log = new ArrayList<>();
    private final Scheduler s = new Scheduler();

    private final class Probe implements Subsystem {
        private final int id;
        private final String name;

        Probe(int id, String name) {
            this.id = id;
            this.name = name;
        }

        @Override public int subsystemId() { return id; }
        @Override public void readSensors(double dt) { log.add(name + ":read"); }
        @Override public void compute(double dt) { log.add(name + ":compute"); }
        @Override public void writeActuators() { log.add(name + ":write"); }
    }

    @Test
    public void aTickRunsFourStagesInOrder() {
        Probe a = new Probe(2, "a"), b = new Probe(0, "b");
        s.registerSubsystems(a, b);
        s.setBulkCacheHook(() -> log.add("bulk"));
        s.setPowerBudgetHook(dt -> log.add("budget"));
        s.registerTrigger(new Trigger(() -> true).onRising(runOnce(() -> log.add("trigger-cmd"))));
        s.schedule(runOnce(() -> log.add("cmd")));

        s.tick(0.01);

        assertEquals("[bulk, a:read, b:read, cmd, trigger-cmd, a:compute, b:compute, budget, a:write, b:write]", log.toString());
        assertEquals(1, s.getTickCount());
    }

    @Test
    public void aTriggerIsPolledBeforeCommandsSoItsCommandRunsInTheSameTick() {
        s.registerTrigger(new Trigger(() -> true).onRising(runOnce(() -> log.add("fired"))));
        s.tick(0.01);
        assertEquals("[fired]", log.toString());
    }

    @Test
    public void registrationOrderIsTheExecutionOrderAndDuplicatesAreIgnored() {
        Probe a = new Probe(5, "a"), b = new Probe(1, "b");
        s.registerSubsystem(a);
        s.registerSubsystem(b);
        s.registerSubsystem(a);
        assertEquals(2, s.getSubsystemCount());
        s.tick(0.01);
        assertEquals("[a:read, b:read, a:compute, b:compute, a:write, b:write]", log.toString());
    }

    @Test(expected = IllegalArgumentException.class)
    public void twoSubsystemsCannotShareAnId() {
        s.registerSubsystem(new Probe(3, "a"));
        s.registerSubsystem(new Probe(3, "b"));
    }

    @Test(expected = IllegalArgumentException.class)
    public void aSubsystemIdMustFitTheMask() {
        s.registerSubsystem(new Probe(16, "x"));
    }

    @Test
    public void aCommandOnlyPreemptsCommandsThatShareASubsystem() {
        Probe arm = new Probe(0, "arm"), claw = new Probe(1, "claw");
        Command armUp = requiring(tracked("armUp"), arm);
        Command clawOpen = requiring(tracked("clawOpen"), claw);
        Command armDown = requiring(tracked("armDown"), arm);
        s.schedule(armUp);
        s.schedule(clawOpen);
        s.schedule(armDown);
        assertEquals("[armUp:start, clawOpen:start, armUp:cancel, armDown:start]", log.toString());
        assertFalse(s.isScheduled(armUp));
        assertTrue(s.isScheduled(clawOpen));
        assertTrue(s.isScheduled(armDown));
        assertEquals(0b11, s.getClaimedMask());
    }

    @Test
    public void schedulingTheSameInstanceTwiceDoesNotRestartIt() {
        Command c = tracked("c");
        s.schedule(c);
        s.schedule(c);
        assertEquals("[c:start]", log.toString());
        assertEquals(1, s.getActiveCommandCount());
    }

    @Test
    public void aDefaultCommandRunsWhenNothingOwnsTheSubsystemAndComesBack() {
        Probe arm = new Probe(4, "arm");
        int[] idleRuns = {0};
        Command idle = requiring(run(() -> idleRuns[0]++), arm);
        s.setDefaultCommand(arm, idle);

        s.tick(0.01);
        assertTrue(s.isScheduled(idle));
        assertEquals(1, idleRuns[0]);

        int[] liftRuns = {0};
        int[] left = {2};
        Command lift = requiring(dt -> { liftRuns[0]++; return --left[0] <= 0; }, arm);
        s.schedule(lift);
        assertFalse(s.isScheduled(idle));
        s.tick(0.01);
        s.tick(0.01);
        assertEquals(2, liftRuns[0]);
        assertFalse(s.isScheduled(lift));
        assertTrue(s.isScheduled(idle));
        assertEquals(2, idleRuns[0]);

        s.tick(0.01);
        assertEquals(3, idleRuns[0]);
    }

    @Test(expected = IllegalArgumentException.class)
    public void aDefaultCommandMustRequireItsSubsystem() {
        s.setDefaultCommand(new Probe(1, "x"), run(() -> { }));
    }

    @Test
    public void triggerEdgesScheduleAndCancelCommands() {
        boolean[] on = {false};
        List<String> events = new ArrayList<>();
        Command held = tracked("held");
        Trigger t = new Trigger(() -> on[0])
                .onRising(runOnce(() -> events.add("rise")))
                .onFalling(runOnce(() -> events.add("fall")))
                .whileHeld(held);
        s.registerTrigger(t);

        s.tick(0.01);
        assertTrue(events.isEmpty());

        on[0] = true;
        s.tick(0.01);
        s.tick(0.01);
        assertEquals("[rise]", events.toString());
        assertTrue(s.isScheduled(held));

        s.tick(0.01);
        assertEquals("[rise]", events.toString());

        on[0] = false;
        s.tick(0.01);
        s.tick(0.01);
        assertEquals("[rise, fall]", events.toString());
        assertFalse(s.isScheduled(held));
        assertTrue(log.contains("held:cancel"));
    }

    @Test
    public void aTriggerAlreadyTrueOnItsFirstPollCountsAsRising() {
        int[] fired = {0};
        s.registerTrigger(new Trigger(() -> true).onRising(runOnce(() -> fired[0]++)));
        s.tick(0.01);
        s.tick(0.01);
        s.tick(0.01);
        assertEquals(1, fired[0]);
    }

    @Test
    public void registeringATriggerTwiceCountsOnce() {
        Trigger t = new Trigger(() -> false);
        s.registerTrigger(t);
        s.registerTrigger(t);
        assertEquals(1, s.getTriggerCount());
    }

    @Test
    public void aThrowingTriggerConditionIsTreatedAsFalse() {
        s.registerTrigger(new Trigger(() -> { throw new IllegalStateException("sensor"); }).onRising(runOnce(() -> log.add("no"))));
        s.tick(0.01);
        s.tick(0.01);
        assertTrue(log.isEmpty());
        assertEquals(2, s.getErrorCount());
    }

    @Test
    public void aFullTableDropsTheCommandAndReportsIt() {
        for (int i = 0; i < Scheduler.MAX_ACTIVE_COMMANDS; i++) s.schedule(run(() -> { }));
        assertEquals(Scheduler.MAX_ACTIVE_COMMANDS, s.getActiveCommandCount());
        Command extra = tracked("extra");
        s.schedule(extra);
        assertFalse(s.isScheduled(extra));
        assertEquals(1, s.getErrorCount());
        assertNotNull(s.getLastError());
        assertEquals("[]", log.toString());
    }

    @Test
    public void aFullSchedulerStillLetsAConflictingCommandTakeOverASlot() {
        Probe arm = new Probe(0, "arm");
        Command first = requiring(tracked("first"), arm);
        s.schedule(first);
        for (int i = 1; i < Scheduler.MAX_ACTIVE_COMMANDS; i++) s.schedule(run(() -> { }));
        Command second = requiring(tracked("second"), arm);
        s.schedule(second);
        assertTrue(s.isScheduled(second));
        assertFalse(s.isScheduled(first));
        assertEquals(0, s.getErrorCount());
    }

    @Test
    public void aThrowingCommandIsCancelledAndTheRestKeepRunning() {
        int[] other = {0};
        Command bad = new Command() {
            @Override public boolean run(double dt) { throw new IllegalStateException("boom"); }
            @Override public void cancel() { log.add("bad:cancel"); }
        };
        s.schedule(bad);
        s.schedule(run(() -> other[0]++));
        s.tick(0.01);
        s.tick(0.01);
        assertEquals(2, other[0]);
        assertEquals(1, s.getErrorCount());
        assertEquals("[bad:cancel]", log.toString());
        assertFalse(s.isScheduled(bad));
    }

    @Test
    public void aCommandWhoseStartThrowsIsNotKept() {
        Command bad = new Command() {
            @Override public void start() { throw new IllegalStateException("init"); }
            @Override public boolean run(double dt) { return false; }
        };
        s.schedule(bad);
        assertFalse(s.isScheduled(bad));
        assertEquals(0, s.getActiveCommandCount());
        assertEquals(1, s.getErrorCount());
    }

    @Test
    public void aThrowingSubsystemDoesNotStopTheOthers() {
        Subsystem broken = new Subsystem() {
            @Override public int subsystemId() { return 7; }
            @Override public void readSensors(double dt) { throw new IllegalStateException("i2c"); }
        };
        s.registerSubsystems(broken, new Probe(1, "ok"));
        s.setBulkCacheHook(() -> { throw new IllegalStateException("hub"); });
        s.tick(0.01);
        assertEquals("[ok:read, ok:compute, ok:write]", log.toString());
        assertEquals(2, s.getErrorCount());
    }

    @Test
    public void cancelAllEndsEverythingAndFreesTheSubsystems() {
        Probe arm = new Probe(0, "arm");
        s.schedule(requiring(tracked("a"), arm));
        s.schedule(tracked("b"));
        s.cancelAll();
        assertEquals("[a:start, b:start, a:cancel, b:cancel]", log.toString());
        assertTrue(s.isIdle());
        assertEquals(0, s.getClaimedMask());
    }

    @Test
    public void resetForgetsEverything() {
        s.registerSubsystem(new Probe(0, "a"));
        s.registerTrigger(new Trigger(() -> false));
        s.schedule(tracked("c"));
        s.reset();
        assertEquals(0, s.getSubsystemCount());
        assertEquals(0, s.getTriggerCount());
        assertEquals(0, s.getActiveCommandCount());
        assertEquals(0, s.getTickCount());
    }

    @Test
    public void updateMeasuresDtFromItsOwnClock() {
        double[] now = {10.0};
        Scheduler timed = new Scheduler(() -> now[0]);
        double[] seen = {-1, -1};
        int[] n = {0};
        timed.schedule(dt -> { seen[n[0]++ % 2] = dt; return false; });
        timed.update();
        now[0] = 10.25;
        timed.update();
        assertEquals(0.0, seen[0], 1e-12);
        assertEquals(0.25, seen[1], 1e-12);
    }

    @Test
    public void aBadDtIsTreatedAsZero() {
        double[] seen = {-1};
        s.schedule(dt -> { seen[0] = dt; return false; });
        s.tick(Double.NaN);
        assertEquals(0.0, seen[0], 0);
        s.tick(-1);
        assertEquals(0.0, seen[0], 0);
    }

    @Test
    public void aCommandScheduledByACommandStartsAtOnceAndFirstRunsNextTick() {
        int[] childRuns = {0};
        Command child = new Command() {
            @Override public void start() { log.add("child:start"); }
            @Override public boolean run(double dt) { childRuns[0]++; return false; }
        };
        s.schedule(runOnce(() -> s.schedule(child)));
        s.tick(0.01);
        assertEquals("[child:start]", log.toString());
        assertEquals(0, childRuns[0]);
        s.tick(0.01);
        assertEquals(1, childRuns[0]);
    }

    @Test
    public void aSteadyStateTickDoesNotAllocate() {
        assumeTrue(Allocations.supported());

        Subsystem quiet = () -> 3;
        Scheduler sched = new Scheduler();
        sched.registerSubsystem(quiet);
        sched.setDefaultCommand(quiet, requiring(run(() -> { }), quiet));
        sched.registerTrigger(new Trigger(() -> false).onRising(Command.NOOP));
        sched.setBulkCacheHook(() -> { });
        sched.setPowerBudgetHook(dt -> { });
        sched.schedule(Commands.sequence(Commands.parallel(run(() -> { }), run(() -> { })), Commands.waitForever()));
        for (int i = 0; i < 20_000; i++) sched.tick(0.01);

        long before = Allocations.currentThreadBytes();
        for (int i = 0; i < 20_000; i++) sched.tick(0.01);
        long grown = Allocations.currentThreadBytes() - before;
        assertTrue("allocated " + grown + " bytes over 20000 ticks", grown < 20_000);
        assertNull(sched.getLastError());
    }

    private Command tracked(String name) {
        return new Command() {
            @Override public void start() { log.add(name + ":start"); }
            @Override public boolean run(double dt) { return false; }
            @Override public void cancel() { log.add(name + ":cancel"); }
        };
    }
}
