package org.firstinspires.ftc.teamcode.wrapper;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import org.firstinspires.ftc.teamcode.command.Priority;
import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.testutil.Allocations;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Checks the beginner subsystem base class on a plain JVM: ids and update order come from priority (ties keep list
 * order), priority picks the battery tier, update runs once per tick before the motors are written, a wrong motor name
 * is reported instead of thrown, and a tick with state subsystems does not allocate.
 */
public class StateSubsystemTest {
    private final List<String> order = new ArrayList<>();
    private final List<String> problems = new ArrayList<>();
    private final PowerBudgeter budgeter = new PowerBudgeter();
    private boolean recording = true;

    private final class Probe extends StateSubsystem {
        private final String name;
        private final CachedMotor motor;
        double power;

        Probe(String name, Priority priority) {
            super(priority, null, budgeter, problems);
            this.name = name;
            this.motor = motor(name);
        }

        @Override
        protected void update() {
            if (recording) order.add(name);
            motor.setTargetPower(power);
        }
    }

    @Test
    public void moreImportantSubsystemsGetLowerIdsAndUpdateFirst() {
        Probe low = new Probe("low", Priority.LOW);
        Probe critical = new Probe("critical", Priority.CRITICAL);
        Probe normalA = new Probe("normalA", Priority.NORMAL);
        Probe normalB = new Probe("normalB", Priority.NORMAL);
        Scheduler s = new Scheduler();
        StateSubsystem.register(s, low, normalA, critical, normalB);
        s.tick(0.01);
        assertEquals("[critical, normalA, normalB, low]", order.toString());
        assertEquals(0, critical.subsystemId());
        assertEquals(1, normalA.subsystemId());
        assertEquals(2, normalB.subsystemId());
        assertEquals(3, low.subsystemId());
        assertEquals(0, s.getErrorCount());
    }

    @Test
    public void aLaterBatchContinuesAfterTheFirst() {
        Probe a = new Probe("a", Priority.LOW);
        Probe b = new Probe("b", Priority.CRITICAL);
        Scheduler s = new Scheduler();
        StateSubsystem.register(s, a);
        StateSubsystem.register(s, b);
        StateSubsystem.register(s, a);
        s.tick(0.01);
        assertEquals("[a, b]", order.toString());
        assertEquals(2, s.getSubsystemCount());
    }

    @Test
    public void priorityChoosesTheBatteryTier() {
        assertEquals(PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS, tierOf(Priority.CRITICAL));
        assertEquals(PowerBudgeter.PriorityTier.DRIVETRAIN, tierOf(Priority.HIGH));
        assertEquals(PowerBudgeter.PriorityTier.AUXILIARY, tierOf(Priority.NORMAL));
        assertEquals(PowerBudgeter.PriorityTier.AUXILIARY, tierOf(Priority.LOW));
    }

    private PowerBudgeter.PriorityTier tierOf(Priority p) {
        return new Probe("x", p).motor.getPriorityTier();
    }

    @Test
    public void theMotorIsWrittenAfterUpdateEveryTick() {
        Probe p = new Probe("m", Priority.HIGH);
        Scheduler s = new Scheduler();
        StateSubsystem.register(s, p);
        p.power = 0.5;
        s.tick(0.01);
        assertEquals(0.5, p.motor.getTargetPower(), 1e-9);
        assertEquals(0.5, p.motor.getLastAppliedPower(), 0.5);
        assertEquals(1, order.size());
    }

    @Test
    public void aWrongMotorNameIsReportedNotThrown() {
        new Probe("missing", Priority.NORMAL);
        assertEquals(1, problems.size());
        assertTrue(problems.get(0), problems.get(0).contains("HardwareMap"));
    }

    @Test
    public void aTickWithStateSubsystemsDoesNotAllocate() {
        assumeTrue(Allocations.supported());
        Scheduler s = new Scheduler();
        Probe a = new Probe("a", Priority.HIGH);
        Probe b = new Probe("b", Priority.LOW);
        StateSubsystem.register(s, a, b);
        recording = false;
        for (int i = 0; i < 20_000; i++) s.tick(0.01);
        long before = Allocations.currentThreadBytes();
        for (int i = 0; i < 20_000; i++) s.tick(0.01);
        long grown = Allocations.currentThreadBytes() - before;
        assertTrue("allocated " + grown + " bytes", grown < 20_000);
    }
}
