package org.firstinspires.ftc.teamcode.templates;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.wrapper.StateSubsystem;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Drives the beginner intake template through a real scheduler: each state gives the power its ifs promise, and a
 * missing motor is listed as a problem while the subsystem keeps running.
 */
public class SampleIntakeSubsystemTest {
    private final List<String> problems = new ArrayList<>();
    private final SampleIntakeSubsystem intake = new SampleIntakeSubsystem(null, new PowerBudgeter(), problems);
    private final Scheduler s = new Scheduler();

    public SampleIntakeSubsystemTest() {
        StateSubsystem.register(s, intake);
    }

    @Test
    public void startsOffAndStopped() {
        s.tick(0.02);
        assertEquals(SampleIntakeSubsystem.State.OFF, intake.getState());
        assertEquals(0.0, intake.getMotor().getTargetPower(), 0);
    }

    @Test
    public void eachStateSetsItsPower() {
        intake.setState(SampleIntakeSubsystem.State.IN);
        s.tick(0.02);
        assertEquals(1.0, intake.getMotor().getTargetPower(), 1e-9);
        intake.setState(SampleIntakeSubsystem.State.OUT);
        s.tick(0.02);
        assertEquals(-0.8, intake.getMotor().getTargetPower(), 1e-9);
        intake.setState(SampleIntakeSubsystem.State.OFF);
        s.tick(0.02);
        assertEquals(0.0, intake.getMotor().getTargetPower(), 1e-9);
    }

    @Test
    public void missingHardwareIsReportedAndTheSubsystemStillRuns() {
        assertEquals(1, problems.size());
        intake.setState(SampleIntakeSubsystem.State.IN);
        for (int i = 0; i < 10; i++) s.tick(0.02);
        assertEquals(0, s.getErrorCount());
    }
}
