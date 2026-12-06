package org.firstinspires.ftc.teamcode.command;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.firstinspires.ftc.teamcode.command.Commands.*;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Checks the command combinators, requirement masks, class-style commands and the state machine on a real {@code
 * Scheduler}.
 */
public class CommandTest {
    private final List<String> log = new ArrayList<>();
    private final Scheduler s = new Scheduler();

    private void tick(int n) {
        for (int i = 0; i < n; i++) s.tick(0.1);
    }

    private Command mark(String name) {
        return runOnce(() -> log.add(name));
    }

    private Command tracked(String name, int ticks) {
        return new Command() {
            int n;
            @Override public void start() { n = 0; log.add(name + ":start"); }
            @Override public boolean run(double dt) { return ++n >= ticks; }
            @Override public void cancel() { log.add(name + ":cancel"); }
        };
    }

    @Test
    public void sequenceRunsInOrderAndChainsInstantCommandsInOneTick() {
        s.schedule(sequence(mark("a"), mark("b"), waitSeconds(0.25), mark("c")));
        tick(1);
        assertEquals("[a, b]", log.toString());
        tick(2);
        assertEquals("[a, b]", log.toString());
        tick(1);
        assertEquals("[a, b, c]", log.toString());
        assertTrue(s.isIdle());
    }

    @Test
    public void parallelWaitsForAll() {
        s.schedule(sequence(parallel(tracked("x", 2), tracked("y", 5)), mark("after")));
        tick(4);
        assertFalse(log.contains("after"));
        tick(1);
        assertTrue(log.contains("after"));
    }

    @Test
    public void raceEndsWithTheFirstAndCancelsTheRest() {
        s.schedule(race(tracked("fast", 2), tracked("slow", 50)));
        tick(2);
        assertTrue(s.isIdle());
        assertTrue(log.contains("slow:cancel"));
        assertFalse(log.contains("fast:cancel"));
    }

    @Test
    public void deadlineEndsWithMainAndCancelsOthers() {
        s.schedule(deadline(tracked("main", 3), tracked("bg", 100), tracked("quick", 1)));
        tick(3);
        assertTrue(s.isIdle());
        assertTrue(log.contains("bg:cancel"));
        assertFalse(log.contains("quick:cancel"));
    }

    @Test
    public void timeoutAndUntil() {
        s.schedule(timeout(waitForever(), 0.35));
        tick(3);
        assertFalse(s.isIdle());
        tick(1);
        assertTrue(s.isIdle());

        boolean[] stop = {false};
        s.schedule(until(waitForever(), () -> stop[0]));
        tick(3);
        assertFalse(s.isIdle());
        stop[0] = true;
        tick(1);
        assertTrue(s.isIdle());
    }

    @Test
    public void conditionalDecidesWhenItStarts() {
        boolean[] flag = {false};
        Command c = conditional(() -> flag[0], mark("yes"), mark("no"));
        flag[0] = true;
        s.schedule(c);
        tick(1);
        flag[0] = false;
        s.schedule(c);
        tick(1);
        assertEquals("[yes, no]", log.toString());
    }

    @Test
    public void commandsAreReusable() {
        Command c = sequence(waitSeconds(0.2), mark("done"));
        s.schedule(c);
        tick(3);
        s.schedule(c);
        tick(3);
        assertEquals("[done, done]", log.toString());
    }

    @Test
    public void repeatRunsNTimes() {
        s.schedule(repeat(3, mark("r")));
        tick(5);
        assertEquals(3, log.size());
        assertTrue(s.isIdle());
    }

    private static Subsystem subsystem(int id) {
        return () -> id;
    }

    @Test
    public void commandsSharingASubsystemReplaceEachOther() {
        Subsystem intake = subsystem(0), shooter = subsystem(1);
        s.schedule(requiring(tracked("one", 100), intake));
        tick(1);
        s.schedule(requiring(tracked("shoot", 100), shooter));
        Command two = requiring(tracked("two", 100), intake);
        s.schedule(two);
        tick(1);
        assertTrue(log.contains("one:cancel"));
        assertFalse(log.contains("shoot:cancel"));
        assertTrue(s.isScheduled(two));
        assertEquals(0b11, s.getClaimedMask());
        s.cancelAll();
        assertTrue(log.contains("two:cancel") && log.contains("shoot:cancel"));
        assertTrue(s.isIdle());
        assertEquals(0, s.getClaimedMask());
    }

    @Test
    public void combinatorsOwnTheUnionOfTheirChildren() {
        Subsystem a = subsystem(0), b = subsystem(1), c = subsystem(2);
        Command inner = requiring(waitSeconds(1), a);
        assertEquals(0b001, inner.requirementsMask());
        assertEquals(0b011, sequence(inner, requiring(waitSeconds(1), b)).requirementsMask());
        assertEquals(0b101, parallel(inner, requiring(waitSeconds(1), c)).requirementsMask());
        assertEquals(0b011, race(inner, requiring(waitSeconds(1), b)).requirementsMask());
        assertEquals(0b110, deadline(requiring(waitSeconds(1), b), requiring(waitSeconds(1), c)).requirementsMask());
        assertEquals(0b101, conditional(() -> true, inner, requiring(waitSeconds(1), c)).requirementsMask());
        assertEquals(0b001, repeat(2, inner).requirementsMask());
        assertEquals(0b001, timeout(inner, 1).requirementsMask());
        assertEquals(0b001, until(inner, () -> false).requirementsMask());
        assertEquals(0b011, requiring(inner, b).requirementsMask());
        assertEquals(0, mark("free").requirementsMask());
    }

    @Test
    public void aSequenceHoldsItsSubsystemsUntilTheLastStep() {
        Subsystem arm = subsystem(3);
        Command seq = requiring(sequence(waitSeconds(0.25), mark("done")), arm);
        s.schedule(seq);
        tick(2);
        assertEquals(1 << 3, s.getClaimedMask());
        tick(2);
        assertEquals(0, s.getClaimedMask());
    }

    @Test
    public void multitaskingRunsEverythingEachLoop() {
        int[] a = {0}, b = {0};
        s.schedule(run(() -> a[0]++));
        s.schedule(run(() -> b[0]++));
        tick(10);
        assertEquals(10, a[0]);
        assertEquals(10, b[0]);
    }

    @Test
    public void aThrowingCommandIsIsolated() {
        int[] other = {0};
        s.schedule(dt -> { throw new IllegalStateException("boom"); });
        s.schedule(run(() -> other[0]++));
        tick(3);
        assertEquals(3, other[0]);
        assertEquals(1, s.getErrorCount());
        assertNotNull(s.getLastError());
    }

    @Test
    public void aCommandCanScheduleAnotherAndCancelAnother() {
        Command victim = requiring(tracked("victim", 100), subsystem(0));
        s.schedule(victim);
        tick(1);
        s.schedule(runOnce(() -> { s.schedule(mark("child")); s.cancel(victim); }));
        tick(2);
        assertTrue(log.contains("child"));
        assertTrue(log.contains("victim:cancel"));
        assertFalse(s.isScheduled(victim));
    }

    @Test
    public void nestedCancelPropagates() {
        Command outer = requiring(sequence(tracked("inner", 100), mark("never")), subsystem(2));
        s.schedule(outer);
        tick(1);
        s.cancel(outer);
        assertTrue(log.contains("inner:cancel"));
        assertFalse(log.contains("never"));
    }

    @Test
    public void commandBaseMapsItsLifecycle() {
        int[] runs = {0};
        CommandBase c = new CommandBase(subsystem(5)) {
            @Override public void init() { log.add("init"); }
            @Override public void execute(double dt) { runs[0]++; }
            @Override public boolean isFinished() { return runs[0] >= 2; }
            @Override public void end(boolean interrupted) { log.add("end:" + interrupted); }
        };
        assertEquals(1 << 5, c.requirementsMask());
        s.schedule(c);
        tick(5);
        assertEquals("[init, end:false]", log.toString());
        assertTrue(s.isIdle());

        log.clear();
        runs[0] = -100;
        s.schedule(c);
        tick(1);
        s.cancel(c);
        assertEquals("[init, end:true]", log.toString());
    }

    enum St { A, B, C, DONE }

    @Test
    public void stateMachineWalksThroughStatesOnDone() {
        StateMachine<St> sm = new StateMachine<>(St.A)
                .state(St.A, sequence(mark("a"), waitSeconds(0.15)))
                .state(St.B, mark("b"))
                .state(St.C, mark("c"))
                .whenDone(St.A, St.B)
                .whenDone(St.B, St.C)
                .whenDone(St.C, St.DONE)
                .terminal(St.DONE);
        s.schedule(sm);
        tick(2);
        assertEquals(St.A, sm.getState());
        tick(1);
        assertEquals(St.B, sm.getState());
        tick(3);
        assertEquals("[a, b, c]", log.toString());
        assertEquals(St.DONE, sm.getState());
        assertTrue(s.isIdle());
    }

    @Test
    public void stateMachineConditionPreemptsAndCancels() {
        boolean[] abort = {false};
        StateMachine<St> sm = new StateMachine<>(St.A)
                .state(St.A, tracked("long", 100))
                .when(St.A, () -> abort[0], St.DONE)
                .terminal(St.DONE);
        s.schedule(sm);
        tick(3);
        assertEquals(St.A, sm.getState());
        abort[0] = true;
        tick(1);
        assertTrue(log.contains("long:cancel"));
        assertTrue(s.isIdle());
    }

    @Test
    public void stateMachineRestartsFromTheInitialState() {
        StateMachine<St> sm = new StateMachine<>(St.A)
                .state(St.A, mark("a"))
                .whenDone(St.A, St.DONE)
                .terminal(St.DONE);
        s.schedule(sm);
        tick(2);
        s.schedule(sm);
        tick(2);
        assertEquals("[a, a]", log.toString());
    }

    @Test
    public void stateMachineOwnsTheRequirementsOfItsStates() {
        StateMachine<St> sm = new StateMachine<>(St.A)
                .state(St.A, requiring(mark("a"), subsystem(1)))
                .state(St.B, requiring(mark("b"), subsystem(4)));
        assertEquals((1 << 1) | (1 << 4), sm.requirementsMask());
    }
}
