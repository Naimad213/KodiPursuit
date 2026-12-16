package org.firstinspires.ftc.teamcode.templates;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiMotor;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiSubsystem;
import org.firstinspires.ftc.teamcode.kodi.utils.MotorTier;

/**
 * The simplest possible mechanism, to copy and edit: a one-motor intake driven directly by power. From your OpMode you
 * call {@code collect()}, {@code eject()}, {@code stop()} or {@code setPower(p)}; every loop the robot's scheduler calls
 * {@code compute} (hands the power to the motor) and {@code writeActuators} (sends it). The motor is a write-cached,
 * battery-aware {@link KodiMotor}, so repeating the same power costs nothing on the hub and the power is scaled when the
 * battery sags. The configuration name, direction and powers come from {@link RobotConfig}, and a wrong name is listed on
 * the Driver Station instead of crashing. {@link #SUBSYSTEM_ID} is the priority: subsystems run from id 0 upwards, so give
 * the mechanism your robot depends on the lowest id (all ids must differ, 0 to 15). To make your own mechanism copy this
 * file and rename it. The second constructor takes a ready motor so the JVM tests can build it without a robot
 * ({@code KodiMotor.detached()}).
 */
public final class Intake extends KodiSubsystem {
    public static final int SUBSYSTEM_ID = 0;

    private final KodiMotor motor;
    private double power = 0.0;
    private double lastDt = 0.01;

    public Intake(KodiRobot robot) {
        this(robot.motor(RobotConfig.HardwareNames.INTAKE, RobotConfig.IntakeConstants.REVERSED, MotorTier.AUXILIARY));
    }

    public Intake(KodiMotor motor) {
        this.motor = motor;
    }

    @Override
    public int subsystemId() {
        return SUBSYSTEM_ID;
    }

    public void collect() {
        setPower(RobotConfig.IntakeConstants.COLLECT_POWER);
    }

    public void eject() {
        setPower(RobotConfig.IntakeConstants.EJECT_POWER);
    }

    public void stop() {
        setPower(0.0);
    }

    public void setPower(double newPower) {
        power = Math.max(-1.0, Math.min(1.0, newPower));
    }

    public double getPower() {
        return power;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake power", "%.2f", power);
    }

    @Override
    public void compute(double dtSeconds) {
        if (dtSeconds > 0) lastDt = dtSeconds;
        motor.setPower(power);
    }

    @Override
    public void writeActuators() {
        motor.flush(lastDt);
    }

    public KodiMotor getMotor() {
        return motor;
    }
}
