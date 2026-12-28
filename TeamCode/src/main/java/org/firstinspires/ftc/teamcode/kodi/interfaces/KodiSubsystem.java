package org.firstinspires.ftc.teamcode.kodi.interfaces;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | class Javadoc (L8-L19): clarify subsystemId sets run order only, MotorTier sets sag power shed.
 */

/**
 * The base class for your own mechanisms (an intake, a lift, a claw): extend it, return an id from
 * {@code subsystemId()} and override only what you need, then register it with {@code robot.add(...)}. The robot's
 * scheduler calls {@code readSensors}, {@code compute} and {@code writeActuators} on every subsystem once per loop,
 * in that order. The id (0 to 15, all different) only sets the scheduler's run order: subsystems run from id 0
 * upwards. It has no effect on power; the {@link org.firstinspires.ftc.teamcode.kodi.utils.MotorTier} (CRITICAL,
 * DRIVETRAIN or AUXILIARY) given to {@code robot.motor(...)} controls how a motor is scaled and shed when the battery
 * sags. A mechanism with no sensors only needs {@code compute} (decide the power) and
 * {@code writeActuators} (send it with {@code motor.flush(dt)}); an error thrown inside any of them is caught and
 * listed instead of stopping the other subsystems.
 */
public abstract class KodiSubsystem implements Subsystem {
    @Override
    public abstract int subsystemId();

    @Override
    public void readSensors(double dtSeconds) {
    }

    @Override
    public void compute(double dtSeconds) {
    }

    @Override
    public void writeActuators() {
    }
}
