package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiSubsystem;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks the robot's safety calls without hardware: emergencyStop zeroes every motor it handed out and keeps the
 * scheduler from restarting anything, shutdown can be called any number of times, and manual driving is harmless on a
 * robot without a drivetrain.
 */
public class KodiRobotSafetyTest {
    private static final class CountingSubsystem extends KodiSubsystem {
        int computes;

        @Override public int subsystemId() { return 0; }

        @Override public void compute(double dtSeconds) { computes++; }
    }

    private final KodiRobot robot = new KodiRobot.Builder(null, null).build();

    @Test
    public void emergencyStopZeroesMotorsAndStopsTheScheduler() {
        CountingSubsystem sub = new CountingSubsystem();
        robot.add(sub);
        KodiMotor motor = robot.motor("intake");
        motor.setPower(0.8);
        assertTrue(robot.update());
        int before = sub.computes;
        assertTrue(before > 0);

        robot.emergencyStop();
        assertTrue(robot.isEmergencyStopped());
        assertEquals(0.0, motor.getPower(), 0);
        assertFalse(robot.update());
        robot.kodiPursuit().goTo(500, 0).execute();
        assertFalse(robot.kodiPursuit().busy());
        robot.shutdown();
        assertEquals(before, sub.computes);
    }

    @Test
    public void emergencyStopAndShutdownCanBeRepeated() {
        robot.emergencyStop();
        robot.emergencyStop();
        robot.shutdown();
        robot.shutdown();
        assertTrue(robot.isEmergencyStopped());
    }

    @Test
    public void shutdownZeroesMotorsAndTheSchedulerRunsOnlyOnce() {
        CountingSubsystem sub = new CountingSubsystem();
        robot.add(sub);
        KodiMotor motor = robot.motor("lift");
        motor.setPower(-0.5);
        robot.shutdown();
        int after = sub.computes;
        assertEquals(0.0, motor.getPower(), 0);
        robot.shutdown();
        assertEquals(after, sub.computes);
    }

    @Test
    public void manualDrivingWithoutADrivetrainDoesNothing() {
        assertFalse(robot.isOk());
        robot.driveFieldCentric(0.5, -0.5, 0.2);
        robot.driveFieldCentric(Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY);
        robot.emergencyStop();
        robot.driveFieldCentric(1, 1, 1);
        robot.shutdown();
        robot.driveFieldCentric(1, 1, 1);
        assertTrue(robot.isEmergencyStopped());
    }
}
