package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class KodiIMU {

    public IMU imu;
    private int multiplier = 1;

    public KodiIMU(HardwareMap hw ,
                   RevHubOrientationOnRobot.LogoFacingDirection logoFacing ,
                   RevHubOrientationOnRobot.UsbFacingDirection usbFacing) {

        imu = hw.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                logoFacing,
                usbFacing
        );

        imu.initialize(new IMU.Parameters(orientation));
        reset();
    }

    public void invertGyro() {
        multiplier *= -1;
    }

    public double getAbsoluteHeading() {
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        return angles.getYaw(AngleUnit.DEGREES) * multiplier;
    }

    public void reset() {
        imu.resetYaw();
    }
}