package org.firstinspires.ftc.teamcode.kodi.interfaces;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Drivetrain contract. Powers are in [-1, 1] with x = strafe right, y = forward, r = rotation (positive =
 * clockwise). {@code driveRobotCentric} moves relative to the robot's own front, {@code driveFieldCentric} relative to
 * the field for a given heading in degrees, and {@code stop} sets every motor to zero power.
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
    void driveRobotCentric(double x, double y, double r);

    void driveFieldCentric(double x, double y, double r, double heading);

    default void stop() {
        driveRobotCentric(0, 0, 0);
    }
}
