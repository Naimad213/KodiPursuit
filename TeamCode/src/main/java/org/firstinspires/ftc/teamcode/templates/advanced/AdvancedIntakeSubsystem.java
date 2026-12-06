package org.firstinspires.ftc.teamcode.templates.advanced;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandBase;
import org.firstinspires.ftc.teamcode.command.Subsystem;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.util.KodiHardware;

import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Level 2 (after the beginner {@code SampleIntakeSubsystem}): a complete, copy-and-edit example of a {@link Subsystem} with an id, sensors and commands: a one-motor intake with a beam-break piece counter.
 * It shows the three-phase contract the {@code Scheduler} drives every loop: {@code readSensors} counts pieces,
 * {@code compute} turns the {@link State} into a motor power, {@code writeActuators} sends it through a
 * {@link CachedMotor} (write caching plus battery budgeting). It is controlled by commands ({@link #runUntilFull},
 * {@link #intakeFor}, {@link #reverseFor}) that own the subsystem while they run, and {@link #idleCommand} is meant
 * as its default command so a finished or interrupted command never leaves the motor spinning. Build it with
 * {@link #fromHardware} so a wrong configuration name is reported instead of crashing, or hand it any
 * {@link BooleanSupplier} sensor (a lambda works in tests). Replace the motor, sensor and states with your own.
 */
public final class AdvancedIntakeSubsystem implements Subsystem {
    public static final int SUBSYSTEM_ID = 0;

    public static final double INTAKE_POWER = 1.0;
    public static final double REVERSE_POWER = -0.8;
    public static final int MAX_PIECES = 3;
    public static final double DEBOUNCE_SECONDS = 0.25;

    public enum State { IDLE, INTAKE, REVERSE, FULL }

    private static final double DEFAULT_DT = 0.01;

    private final CachedMotor motor;
    private final BooleanSupplier pieceDetected;

    private State state = State.IDLE;
    private int pieces;
    private boolean wasDetected;
    private double sinceLastPiece = DEBOUNCE_SECONDS;
    private double lastDt = DEFAULT_DT;

    public AdvancedIntakeSubsystem(DcMotorEx rawMotor, BooleanSupplier pieceDetected, PowerBudgeter budgeter) {
        this.motor = new CachedMotor(rawMotor, PowerBudgeter.PriorityTier.AUXILIARY, budgeter);
        this.motor.configure(DcMotorSimple.Direction.FORWARD, DcMotor.RunMode.RUN_WITHOUT_ENCODER,
                DcMotor.ZeroPowerBehavior.BRAKE);
        this.pieceDetected = pieceDetected != null ? pieceDetected : () -> false;
    }

    public static AdvancedIntakeSubsystem fromHardware(HardwareMap hw, String motorName, String beamBreakName,
                                                     PowerBudgeter budgeter, List<String> problems) {
        DcMotorEx motor = KodiHardware.safeGet(hw, DcMotorEx.class, motorName, "intake motor", problems);
        DigitalChannel beam = beamBreakName == null ? null
                : KodiHardware.safeGet(hw, DigitalChannel.class, beamBreakName, "intake beam-break sensor", problems);
        if (beam != null) beam.setMode(DigitalChannel.Mode.INPUT);
        BooleanSupplier sensor = beam == null ? () -> false : () -> !beam.getState();
        return new AdvancedIntakeSubsystem(motor, sensor, budgeter);
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    @Override
    public void readSensors(double dtSeconds) {
        sinceLastPiece += dtSeconds > 0 ? dtSeconds : DEFAULT_DT;
        boolean detected = pieceDetected.getAsBoolean();
        boolean newPiece = detected && !wasDetected && sinceLastPiece >= DEBOUNCE_SECONDS;
        wasDetected = detected;
        if (!newPiece) return;
        if (state == State.INTAKE) {
            sinceLastPiece = 0;
            pieces = Math.min(MAX_PIECES, pieces + 1);
            if (pieces >= MAX_PIECES) state = State.FULL;
        } else if (state == State.REVERSE) {
            sinceLastPiece = 0;
            pieces = Math.max(0, pieces - 1);
        }
    }

    @Override
    public void compute(double dtSeconds) {
        lastDt = dtSeconds > 0 ? dtSeconds : DEFAULT_DT;
        double power = 0;
        if (state == State.INTAKE) power = INTAKE_POWER;
        else if (state == State.REVERSE) power = REVERSE_POWER;
        motor.setTargetPower(power);
    }

    @Override
    public void writeActuators() {
        motor.flush(lastDt);
    }

    public void requestState(State requested) {
        if (requested == null) return;
        if (requested == State.INTAKE && pieces >= MAX_PIECES) {
            state = State.FULL;
            return;
        }
        state = requested;
    }

    public void toggleIntake() {
        requestState(state == State.INTAKE ? State.IDLE : State.INTAKE);
    }

    public void setPieceCount(int count) {
        pieces = Math.max(0, Math.min(MAX_PIECES, count));
        if (pieces < MAX_PIECES && state == State.FULL) state = State.IDLE;
    }

    public Command runUntilFull() {
        return new CommandBase(this) {
            @Override public void init() { requestState(State.INTAKE); }
            @Override public boolean isFinished() { return state == State.FULL; }
            @Override public void end(boolean interrupted) { if (state == State.INTAKE) state = State.IDLE; }
        };
    }

    public Command intakeFor(double seconds) {
        return new CommandBase(this) {
            private double elapsed;
            @Override public void init() { elapsed = 0; requestState(State.INTAKE); }
            @Override public void execute(double dt) { elapsed += dt; }
            @Override public boolean isFinished() { return elapsed >= seconds || state == State.FULL; }
            @Override public void end(boolean interrupted) { if (state == State.INTAKE) state = State.IDLE; }
        };
    }

    public Command reverseFor(double seconds) {
        return new CommandBase(this) {
            private double elapsed;
            @Override public void init() { elapsed = 0; requestState(State.REVERSE); }
            @Override public void execute(double dt) { elapsed += dt; }
            @Override public boolean isFinished() { return elapsed >= seconds; }
            @Override public void end(boolean interrupted) { if (state == State.REVERSE) state = State.IDLE; }
        };
    }

    public Command idleCommand() {
        return new CommandBase(this) {
            @Override public void execute(double dt) {
                if (state == State.INTAKE || state == State.REVERSE) state = State.IDLE;
            }
        };
    }

    public State getState() {
        return state;
    }

    public int getPieceCount() {
        return pieces;
    }

    public boolean isFull() {
        return state == State.FULL;
    }

    public CachedMotor getMotor() {
        return motor;
    }
}
