package org.firstinspires.ftc.teamcode.templates.advanced;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Drives the sample intake through a real {@code Scheduler} with a fake beam-break: piece counting and debounce,
 * the commands that own the subsystem, the default command, and the missing-hardware path.
 */
public class AdvancedIntakeSubsystemTest {
    private final boolean[] beam = {false};
    private final AdvancedIntakeSubsystem intake =
            new AdvancedIntakeSubsystem(null, () -> beam[0], new PowerBudgeter());
    private final Scheduler s = new Scheduler();

    public AdvancedIntakeSubsystemTest() {
        s.registerSubsystem(intake);
    }

    private void ticks(int n) {
        for (int i = 0; i < n; i++) s.tick(0.05);
    }

    private void passAPiece() {
        beam[0] = true;
        ticks(1);
        beam[0] = false;
        ticks(6);
    }

    @Test
    public void startsIdleAndStopped() {
        ticks(3);
        assertEquals(AdvancedIntakeSubsystem.State.IDLE, intake.getState());
        assertEquals(0, intake.getPieceCount());
        assertEquals(0.0, intake.getMotor().getTargetPower(), 0);
    }

    @Test
    public void runUntilFullCountsPiecesStopsAtTheLimitAndFinishes() {
        Command c = intake.runUntilFull();
        s.schedule(c);
        ticks(1);
        assertEquals(AdvancedIntakeSubsystem.State.INTAKE, intake.getState());
        assertEquals(AdvancedIntakeSubsystem.INTAKE_POWER, intake.getMotor().getLastWrittenPower(), 1e-9);

        for (int i = 0; i < AdvancedIntakeSubsystem.MAX_PIECES; i++) passAPiece();

        assertEquals(AdvancedIntakeSubsystem.MAX_PIECES, intake.getPieceCount());
        assertTrue(intake.isFull());
        assertFalse(s.isScheduled(c));
        assertEquals(0.0, intake.getMotor().getLastWrittenPower(), 1e-9);
    }

    @Test
    public void aSecondEdgeInsideTheDebounceWindowIsOnePiece() {
        s.schedule(intake.runUntilFull());
        beam[0] = true;
        ticks(1);
        beam[0] = false;
        ticks(1);
        beam[0] = true;
        ticks(1);
        assertEquals(1, intake.getPieceCount());
    }

    @Test
    public void aPieceAlreadyInTheBeamWhenIntakeStartsIsNotCounted() {
        beam[0] = true;
        ticks(2);
        s.schedule(intake.runUntilFull());
        ticks(6);
        assertEquals(0, intake.getPieceCount());
    }

    @Test
    public void intakeForStopsAfterItsTime() {
        Command c = intake.intakeFor(0.5);
        s.schedule(c);
        ticks(8);
        assertTrue(s.isScheduled(c));
        ticks(4);
        assertFalse(s.isScheduled(c));
        assertEquals(AdvancedIntakeSubsystem.State.IDLE, intake.getState());
    }

    @Test
    public void reverseRunsBackwardsAndCountsPiecesDownToZero() {
        intake.setPieceCount(1);
        s.schedule(intake.reverseFor(5));
        ticks(1);
        assertEquals(AdvancedIntakeSubsystem.REVERSE_POWER, intake.getMotor().getLastWrittenPower(), 1e-9);
        passAPiece();
        assertEquals(0, intake.getPieceCount());
        passAPiece();
        assertEquals(0, intake.getPieceCount());
    }

    @Test
    public void cancellingACommandStopsTheMotor() {
        Command c = intake.runUntilFull();
        s.schedule(c);
        ticks(2);
        s.cancel(c);
        ticks(1);
        assertEquals(AdvancedIntakeSubsystem.State.IDLE, intake.getState());
        assertEquals(0.0, intake.getMotor().getLastWrittenPower(), 1e-9);
    }

    @Test
    public void aNewIntakeCommandReplacesTheOldOneBecauseTheyShareTheSubsystem() {
        Command spit = intake.reverseFor(5);
        Command take = intake.runUntilFull();
        s.schedule(spit);
        ticks(1);
        s.schedule(take);
        assertFalse(s.isScheduled(spit));
        assertTrue(s.isScheduled(take));
        ticks(1);
        assertEquals(AdvancedIntakeSubsystem.State.INTAKE, intake.getState());
    }

    @Test
    public void theDefaultCommandSwitchesOffAMotorNobodyOwns() {
        s.setDefaultCommand(intake, intake.idleCommand());
        intake.requestState(AdvancedIntakeSubsystem.State.INTAKE);
        ticks(1);
        assertEquals(AdvancedIntakeSubsystem.State.IDLE, intake.getState());
        assertEquals(0.0, intake.getMotor().getLastWrittenPower(), 1e-9);
    }

    @Test
    public void aFullIntakeIgnoresRequestsToIntakeMore() {
        intake.setPieceCount(AdvancedIntakeSubsystem.MAX_PIECES);
        intake.requestState(AdvancedIntakeSubsystem.State.INTAKE);
        assertEquals(AdvancedIntakeSubsystem.State.FULL, intake.getState());
        intake.toggleIntake();
        assertEquals(AdvancedIntakeSubsystem.State.FULL, intake.getState());
        intake.setPieceCount(0);
        assertEquals(AdvancedIntakeSubsystem.State.IDLE, intake.getState());
    }

    @Test
    public void missingHardwareIsReportedAndTheSubsystemStillRuns() {
        List<String> problems = new ArrayList<>();
        AdvancedIntakeSubsystem broken = AdvancedIntakeSubsystem.fromHardware(
                null, "intake", "beamBreak", new PowerBudgeter(), problems);
        assertEquals(2, problems.size());
        Scheduler sched = new Scheduler();
        sched.registerSubsystem(broken);
        sched.schedule(broken.runUntilFull());
        for (int i = 0; i < 10; i++) sched.tick(0.05);
        assertEquals(AdvancedIntakeSubsystem.State.INTAKE, broken.getState());
        assertEquals(0, sched.getErrorCount());
    }
}
