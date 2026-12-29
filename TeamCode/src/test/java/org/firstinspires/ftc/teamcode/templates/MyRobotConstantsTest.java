package org.firstinspires.ftc.teamcode.templates;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kodi.builders.DriveConstants;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import org.firstinspires.ftc.teamcode.kodi.builders.TwoWheelConstants;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * Checks the template constants, how typed tuning numbers reach KodiConfig and the builder's reporting of incomplete ones (see the README, Developing > Tests).
 */
public class MyRobotConstantsTest {
    private final PursuitParams saved = new PursuitParams();
    private double savedTicksPerMm;

    @Before
    public void saveConfig() {
        KodiConfig.fill(saved);
        savedTicksPerMm = KodiConfig.TICKS_PER_MM;
    }

    @After
    public void restoreConfig() {
        KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                saved.rV, saved.rA, saved.rBr);
        KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        KodiConfig.TICKS_PER_MM = savedTicksPerMm;
    }

    private static double[] config() {
        return new double[]{KodiConfig.hV, KodiConfig.hA, KodiConfig.hBr,
                KodiConfig.vV, KodiConfig.vA, KodiConfig.vBr,
                KodiConfig.rV, KodiConfig.rA, KodiConfig.rBr,
                KodiConfig.toleranceXY, KodiConfig.toleranceR, KodiConfig.targetR, KodiConfig.targetT};
    }

    private static void presetConfig() {
        KodiConfig.setPursuitConstants(1, 2, 3, 4, 5, 6, 7, 8, 9);
        KodiConfig.setTolerance(10, 11, 12, 13);
    }

    @Test
    public void typedPursuitNumbersAreAppliedInOrder() {
        presetConfig();
        KodiConfig.applyPursuitConstants(21, 22, 23, 24, 25, 26, 27, 28, 29);
        KodiConfig.applyTolerance(30, 31, 32, 33);
        assertArrayEquals(new double[]{21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33}, config(), 0);
    }

    @Test
    public void zerosLeaveTheLiveValuesAlone() {
        presetConfig();
        KodiConfig.applyPursuitConstants(0, 22, 0, 0, 0, 26, 0, 0, 0);
        KodiConfig.applyTolerance(0, 31, 0, 33);
        assertArrayEquals(new double[]{1, 22, 3, 4, 5, 26, 7, 8, 9, 10, 31, 12, 33}, config(), 0);
    }

    @Test
    public void setTicksPerMmAppliesPositiveFiniteAndIgnoresInvalidValues() {
        KodiConfig.TICKS_PER_MM = 12.5;
        KodiConfig.setTicksPerMm(19.894);
        assertEquals(19.894, KodiConfig.TICKS_PER_MM, 0);

        KodiConfig.setTicksPerMm(0);
        KodiConfig.setTicksPerMm(-5.0);
        KodiConfig.setTicksPerMm(Double.NaN);
        KodiConfig.setTicksPerMm(Double.POSITIVE_INFINITY);
        KodiConfig.setTicksPerMm(Double.NEGATIVE_INFINITY);
        assertEquals(19.894, KodiConfig.TICKS_PER_MM, 0);
    }

    @Test
    public void shippedZeroConstantsChangeNothing() {
        presetConfig();
        double[] before = config();
        MyRobot.setConstants();
        MyRobot.builder(null, null);
        assertArrayEquals(before, config(), 0);
        assertEquals(13, KodiConfig.targetT, 0);
    }

    @Test
    public void theTemplateConstantsAreFilledIn() {
        assertNotNull(MyRobot.driveConstants);
        assertNotNull(MyRobot.pinpointConstants);
        assertNotNull(MyRobot.twoWheelConstants);
        assertTrue(MyRobot.pinpointConstants.forwardIsX);
    }

    @Test
    public void incompleteDriveConstantsAreListedAsAProblem() {
        KodiRobot r = new KodiRobot.Builder(null, null).drive(new DriveConstants()).build();
        assertFalse(r.isOk());
        assertTrue(r.getProblems().get(0).contains("DriveConstants"));
    }

    @Test
    public void aMissingDrivetrainIsReportedEvenWhenAnotherNoteExists() {
        KodiRobot r = new KodiRobot.Builder(null, null)
                .localizer(new TwoWheelConstants().verticalEncoder("a").horizontalEncoder("b"))
                .build();
        boolean drivetrain = false;
        for (String p : r.getProblems()) drivetrain |= p.contains("No drivetrain");
        assertTrue(r.getProblems().toString(), drivetrain);
    }

    @Test
    public void aMissingMotorNameIsReportedOnlyOnce() {
        KodiRobot r = new KodiRobot.Builder(null, null).drive(new DriveConstants()).build();
        int count = 0;
        for (String p : r.getProblems()) if (p.contains("No drivetrain") || p.contains("DriveConstants")) count++;
        assertTrue(r.getProblems().toString(), count == 1);
    }

    @Test
    public void twoWheelConstantsWithoutAHubOrientationAreListed() {
        KodiRobot r = new KodiRobot.Builder(null, null)
                .drive(MyRobot.driveConstants)
                .localizer(new TwoWheelConstants().verticalEncoder("a").horizontalEncoder("b"))
                .build();
        assertFalse(r.isOk());
        boolean found = false;
        for (String p : r.getProblems()) found |= p.contains("hubOrientation");
        assertTrue(found);
    }
}
