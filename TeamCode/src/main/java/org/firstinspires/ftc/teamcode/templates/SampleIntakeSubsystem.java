package org.firstinspires.ftc.teamcode.templates;

import org.firstinspires.ftc.teamcode.command.Subsystem;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

/**
 * The simplest possible mechanism, to copy and edit: a one-motor intake with three states, OFF, IN and OUT. From your
 * OpMode you only ever call {@code setState(State.IN)}; every loop {@code compute} turns the state into a motor power
 * with plain ifs and {@code writeActuators} sends it (the {@link CachedMotor} skips repeated writes and scales power
 * when the battery sags). {@link #SUBSYSTEM_ID} is the priority: the scheduler runs subsystems from id 0 upwards, so
 * give the mechanism your robot depends on the lowest id (ids must be different, 0 to 15). To make your own, copy this
 * file, rename the states ({@code OPEN / CLOSED}, {@code UP / DOWN}), change the configuration name in
 * {@code robot.motor("intake", ...)} and set your own powers. A wrong name is listed on the Driver Station instead of
 * crashing. The second constructor takes a ready motor so the JVM tests can build it without a robot.
 */
public final class SampleIntakeSubsystem implements Subsystem {
    public static final int SUBSYSTEM_ID = 0;

    public enum State { OFF, IN, OUT }

    private final CachedMotor motor;
    private State state = State.OFF;
    private double lastDt = 0.01;

    public SampleIntakeSubsystem(KodiRobot robot) {
        this(robot.motor("intake", PowerBudgeter.PriorityTier.AUXILIARY));
    }

    public SampleIntakeSubsystem(CachedMotor motor) {
        this.motor = motor;
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    public void setState(State newState) {
        state = newState;
    }

    public State getState() {
        return state;
    }

    @Override
    public void compute(double dtSeconds) {
        if (dtSeconds > 0) lastDt = dtSeconds;
        if (state == State.IN) {
            motor.setTargetPower(1.0);
        } else if (state == State.OUT) {
            motor.setTargetPower(-0.8);
        } else {
            motor.setTargetPower(0);
        }
    }

    @Override
    public void writeActuators() {
        motor.flush(lastDt);
    }

    public CachedMotor getMotor() {
        return motor;
    }
}
