package org.firstinspires.ftc.teamcode.kodi.wrappers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Checks motor write caching (deadband, exact zero, sign flips), non-finite power and the power budgeter's droop,
 * load-shed and slew behaviour.
 */
public class HardwareLogicTest {
    private static CachedMotor motor(PowerBudgeter b) {
        return new CachedMotor(null, PowerBudgeter.PriorityTier.DRIVETRAIN, b);
    }

    @Test
    public void identicalPowerIsNotWrittenTwice() {
        CachedMotor m = motor(new PowerBudgeter());
        m.setTargetPower(0.5);
        assertTrue(m.flush(0.01));
        m.setTargetPower(0.5);
        assertFalse(m.flush(0.01));
        m.setTargetPower(0.5009);
        assertFalse(m.flush(0.01));
        m.setTargetPower(0.504);
        assertTrue(m.flush(0.01));
        assertEquals(2, m.getHardwareWriteCount());
        assertEquals(2, m.getDeadbandSkipCount());
    }

    @Test
    public void stopAndSignFlipAlwaysFlush() {
        CachedMotor m = motor(new PowerBudgeter());
        m.setTargetPower(0.001);
        m.flush(0.01);
        m.setTargetPower(0.0);
        assertTrue("exact zero must always be written", m.flush(0.01));
        m.setTargetPower(0.001);
        assertFalse("0.0 to 0.001 is inside the deadband", m.flush(0.01));
        m.setTargetPower(0.0015);
        m.flush(0.01);
        m.setTargetPower(0.01);
        assertTrue(m.flush(0.01));
        m.setTargetPower(0.0095);
        assertFalse(m.flush(0.01));
        m.setTargetPower(-0.0005);
        assertTrue("sign flip must be written even inside the deadband", m.flush(0.01));
    }

    @Test
    public void nonFinitePowerBecomesZero() {
        CachedMotor m = motor(null);
        m.setTargetPower(Double.NaN);
        assertEquals(0, m.getTargetPower(), 0);
        m.setTargetPower(5);
        assertEquals(1, m.getTargetPower(), 0);
    }

    @Test
    public void drivetrainIsScaledDownOnLowBatteryAndAuxiliaryIsShed() {
        PowerBudgeter b = new PowerBudgeter();
        b.update(12.5);
        assertEquals(1.0, b.getDrivetrainScale(), 1e-12);
        b.update(10.0);
        assertTrue(b.getDrivetrainScale() < 1.0 && b.getDrivetrainScale() > 0.55);
        b.update(9.0);
        assertTrue(b.isLoadShedActive());
        assertEquals(0.55, b.getDrivetrainScale(), 1e-12);
        assertEquals(0.0, b.getAuxiliaryScale(), 1e-12);
        b.update(10.0);
        assertTrue(b.isLoadShedActive());
        b.update(10.3);
        assertFalse(b.isLoadShedActive());
    }

    @Test
    public void ballisticsKeepsVelocityByRaisingPowerAsVoltageSags() {
        PowerBudgeter b = new PowerBudgeter();
        b.update(10.0);
        assertEquals(1.2, b.getVoltageCompensationScale(), 1e-9);
        double p = b.computeBudgetedPower(PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS, 0.5, 0.6, 0.01, 0);
        assertEquals(0.6, p, 1e-9);
    }

    @Test
    public void slewLimitsDroopAndNeverDelaysAStop() {
        PowerBudgeter b = new PowerBudgeter();
        b.update(10.0);
        double p = b.computeBudgetedPower(PowerBudgeter.PriorityTier.DRIVETRAIN, 1.0, 0.0, 0.01, 0);
        assertEquals(0.022, p, 1e-9);
        assertEquals(0.0, b.computeBudgetedPower(PowerBudgeter.PriorityTier.DRIVETRAIN, 0.0, 0.9, 0.01, 0), 0);
    }

    @Test
    public void garbageVoltageFallsBackToNominal() {
        PowerBudgeter b = new PowerBudgeter();
        b.update(Double.NaN);
        assertEquals(12.0, b.getCurrentBatteryVoltage(), 0);
        b.update(-3);
        assertEquals(12.0, b.getCurrentBatteryVoltage(), 0);
    }

    @Test
    public void hubManagerWithoutHardwareIsSafe() {
        LynxHubManager h = new LynxHubManager(false);
        h.clearBulkCaches();
        h.setSimulatedBatteryVoltage(11.3);
        PowerBudgeter b = new PowerBudgeter();
        b.update(h);
        assertEquals(11.3, b.getCurrentBatteryVoltage(), 0);
        assertFalse(b.hasExternalServoPowerInjector());
    }
}
