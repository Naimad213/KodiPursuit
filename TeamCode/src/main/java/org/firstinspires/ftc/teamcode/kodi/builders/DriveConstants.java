package org.firstinspires.ftc.teamcode.kodi.builders;

import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;

/**
 * The drivetrain of your robot as one chainable object: the four configuration
 * names and whether each motor must be reversed so that positive power drives the robot forward (find out with the
 * motor-direction test of the tuner). Put one in your {@code MyRobot} class and hand it to
 * {@code KodiRobot.Builder.drive(...)}. A name left out is reported on the Driver Station instead of crashing.
 */
public final class DriveConstants {
 public String frontLeftName, frontRightName, backLeftName, backRightName;
 public boolean frontLeftReversed, frontRightReversed, backLeftReversed, backRightReversed;

    public DriveConstants frontLeft(String configurationName, boolean reversed) {
        frontLeftName = configurationName;
        frontLeftReversed = reversed;
        return this;
    }

    public DriveConstants frontRight(String configurationName, boolean reversed) {
        frontRightName = configurationName;
        frontRightReversed = reversed;
        return this;
    }

    public DriveConstants backLeft(String configurationName, boolean reversed) {
        backLeftName = configurationName;
        backLeftReversed = reversed;
        return this;
    }

    public DriveConstants backRight(String configurationName, boolean reversed) {
        backRightName = configurationName;
        backRightReversed = reversed;
        return this;
    }
}
