package org.firstinspires.ftc.teamcode.templates;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.junit.Test;

/**
 * Drives the beginner intake template through a real scheduler with no hardware: it starts off, each state gives the
 * power its ifs promise, and the motor write goes through after compute.
 */
public class SampleIntakeSubsystemTest {
    private final CachedMotor motor = new CachedMotor(null, PowerBudgeter.PriorityTier.AUXILIARY, new PowerBudgeter());
    private final SampleIntakeSubsystem intake = new SampleIntakeSubsystem(motor);
    private final Scheduler s = new Scheduler();

    public SampleIntakeSubsystemTest() {
        s.registerSubsystem(intake);
    }

    @Test
    public void startsOffAndStopped() {
        s.tick(0.02);
        assertEquals(SampleIntakeSubsystem.State.OFF, intake.getState());
        assertEquals(0.0, motor.getTargetPower(), 0);
        assertEquals(SampleIntakeSubsystem.SUBSYSTEM_ID, intake.subsystemId());
    }

    @Test
    public void eachStateSetsItsPower() {
        intake.setState(SampleIntakeSubsystem.State.IN);
        s.tick(0.02);
        assertEquals(1.0, motor.getTargetPower(), 1e-9);
        intake.setState(SampleIntakeSubsystem.State.OUT);
        s.tick(0.02);
        assertEquals(-0.8, motor.getTargetPower(), 1e-9);
        intake.setState(SampleIntakeSubsystem.State.OFF);
        s.tick(0.02);
        assertEquals(0.0, motor.getTargetPower(), 1e-9);
    }

    @Test
    public void theMotorIsWrittenEveryTickAfterCompute() {
        intake.setState(SampleIntakeSubsystem.State.IN);
        s.tick(0.02);
        assertEquals(1.0, motor.getLastAppliedPower(), 0.5);
        assertEquals(0, s.getErrorCount());
    }
}
