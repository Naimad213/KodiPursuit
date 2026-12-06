package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.command.Priority;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;
import org.firstinspires.ftc.teamcode.wrapper.StateSubsystem;

import java.util.List;

/**
 * The simplest possible mechanism, to copy and edit: a one-motor intake with three states, OFF, IN and OUT. From your
 * OpMode you only ever call {@code setState(State.IN)}; every loop {@code update()} reads the state with plain ifs
 * and sets the motor power, and the base class writes it. There are no sensors, ids or commands. To make your own,
 * copy this file, rename the states ({@code OPEN / CLOSED}, {@code UP / DOWN}), change the configuration name in
 * {@code motor("intake")}, pick a {@link Priority} (CRITICAL for the mechanism the robot cannot do without, LOW for
 * a nice-to-have) and set your own powers. The second constructor takes the pieces directly so the JVM tests can
 * build it without a robot.
 */
public final class SampleIntakeSubsystem extends StateSubsystem {
    public enum State { OFF, IN, OUT }

    private final CachedMotor motor;
    private State state = State.OFF;

    public SampleIntakeSubsystem(KodiRobot robot) {
        super(Priority.NORMAL, robot);
        motor = motor("intake");
    }

    public SampleIntakeSubsystem(HardwareMap hardwareMap, PowerBudgeter budgeter, List<String> problems) {
        super(Priority.NORMAL, hardwareMap, budgeter, problems);
        motor = motor("intake");
    }

    public void setState(State newState) {
        state = newState;
    }

    public State getState() {
        return state;
    }

    @Override
    protected void update() {
        if (state == State.IN) {
            motor.setTargetPower(1.0);
        } else if (state == State.OUT) {
            motor.setTargetPower(-0.8);
        } else {
            motor.setTargetPower(0);
        }
    }

    public CachedMotor getMotor() {
        return motor;
    }
}
