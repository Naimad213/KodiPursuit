package org.firstinspires.ftc.teamcode.templates;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kodi.builders.DriveConstants;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import org.firstinspires.ftc.teamcode.kodi.builders.TwoWheelConstants;
import org.junit.Test;

/**
 * Checks the template constants and the builder's reporting of incomplete ones (see the README, Developing > Tests).
 */
public class MyRobotConstantsTest {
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
