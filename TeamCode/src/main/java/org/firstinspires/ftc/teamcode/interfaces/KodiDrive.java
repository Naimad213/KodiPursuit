package org.firstinspires.ftc.teamcode.interfaces;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Interface for robot drivetrain movement.
 */
public interface KodiDrive {

    void init(
            HardwareMap hw,
            String fl,
            String fr,
            String bl,
            String br,
            boolean flRev,
            boolean frRev,
            boolean blRev,
            boolean brRev
    );
    /**
     * Drives the robot relative to its own front.
     * @param x Strafe power (-1 to 1)
     * @param y Forward power (-1 to 1)
     * @param r Rotation power (-1 to 1)
     */
    void driveRobotCentric(double x, double y, double r);

    /**
     * Drives the robot relative to the field.
     * @param x Strafe power (-1 to 1)
     * @param y Forward power (-1 to 1)
     * @param r Rotation power (-1 to 1)
     * @param heading Current robot heading in degrees
     */
    void driveFieldCentric(double x, double y, double r, double heading);
}
