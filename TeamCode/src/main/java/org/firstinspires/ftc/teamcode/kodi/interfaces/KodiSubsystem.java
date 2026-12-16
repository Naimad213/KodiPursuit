package org.firstinspires.ftc.teamcode.kodi.interfaces;

/**
 * The base class for your own mechanisms (an intake, a lift, a claw): extend it, return an id from
 * {@code subsystemId()} and override only what you need, then register it with {@code robot.add(...)}. The robot's
 * scheduler calls {@code readSensors}, {@code compute} and {@code writeActuators} on every subsystem once per loop,
 * in that order. The id is the priority: ids must be different (0 to 15), subsystems run from id 0 upwards, and the one
 * with the lowest id also keeps its motor power longest when the battery sags, so give the mechanism your robot depends on
 * the most the lowest id. A mechanism with no sensors only needs {@code compute} (decide the power) and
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
