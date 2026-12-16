package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.utils.MotorTier;

/**
 * A motor for your own mechanisms, made with {@code robot.motor("name")}. Call {@code setPower(p)} whenever you like
 * and {@code flush(dt)} once per loop (from {@code writeActuators}): the write only reaches the hub when the power
 * really changed, the power is scaled when the battery sags according to the motor's {@link MotorTier}, and a wrong
 * configuration name is listed on the Driver Station instead of crashing (the motor then simply does nothing).
 * {@code detached()} makes a motor with no hardware behind it, so your subsystem can be tested on a laptop.
 */
public final class KodiMotor {
    private final CachedMotor motor;

    KodiMotor(CachedMotor motor) {
        this.motor = motor;
    }

    public static KodiMotor detached() {
        return new KodiMotor(new CachedMotor(null, PowerBudgeter.PriorityTier.AUXILIARY, new PowerBudgeter()));
    }

    public void setPower(double power) {
        motor.setTargetPower(power);
    }

    public double getPower() {
        return motor.getTargetPower();
    }

    public double getAppliedPower() {
        return motor.getLastAppliedPower();
    }

    public void flush(double dtSeconds) {
        motor.flush(dtSeconds);
    }

    public long getHardwareWriteCount() {
        return motor.getHardwareWriteCount();
    }
}
