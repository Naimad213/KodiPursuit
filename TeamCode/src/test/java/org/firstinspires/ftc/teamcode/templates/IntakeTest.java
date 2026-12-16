package org.firstinspires.ftc.teamcode.templates;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiMotor;
import org.junit.Test;

/**
 * Drives the beginner intake template the way the robot's scheduler does, with no hardware (a detached motor): it
 * starts stopped, collect / eject / stop / setPower give the powers from {@link RobotConfig}, power is clamped, and the
 * motor gets the power in compute and the write in writeActuators.
 */
public class IntakeTest {
    private final KodiMotor motor = KodiMotor.detached();
    private final Intake intake = new Intake(motor);

    private void tick() {
        intake.compute(0.02);
        intake.writeActuators();
    }

    @Test
    public void startsStopped() {
        tick();
        assertEquals(0.0, intake.getPower(), 0);
        assertEquals(0.0, motor.getPower(), 0);
        assertEquals(Intake.SUBSYSTEM_ID, intake.subsystemId());
    }

    @Test
    public void collectEjectAndStopUseTheConfigPowers() {
        intake.collect();
        tick();
        assertEquals(RobotConfig.IntakeConstants.COLLECT_POWER, motor.getPower(), 1e-9);
        intake.eject();
        tick();
        assertEquals(RobotConfig.IntakeConstants.EJECT_POWER, motor.getPower(), 1e-9);
        intake.stop();
        tick();
        assertEquals(0.0, motor.getPower(), 1e-9);
    }

    @Test
    public void setPowerIsClamped() {
        intake.setPower(7);
        assertEquals(1.0, intake.getPower(), 0);
        intake.setPower(-3);
        assertEquals(-1.0, intake.getPower(), 0);
    }

    @Test
    public void nothingReachesTheMotorUntilCompute() {
        intake.collect();
        assertEquals(0.0, motor.getPower(), 0);
        tick();
        assertEquals(RobotConfig.IntakeConstants.COLLECT_POWER, motor.getPower(), 1e-9);
    }

    @Test
    public void aChangedConfigPowerIsUsedByTheNextCollect() {
        double original = RobotConfig.IntakeConstants.COLLECT_POWER;
        try {
            RobotConfig.IntakeConstants.COLLECT_POWER = 0.4;
            intake.collect();
            tick();
            assertEquals(0.4, motor.getPower(), 1e-9);
        } finally {
            RobotConfig.IntakeConstants.COLLECT_POWER = original;
        }
    }
}
