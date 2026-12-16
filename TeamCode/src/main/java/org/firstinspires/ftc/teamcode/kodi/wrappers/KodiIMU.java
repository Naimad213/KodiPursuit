package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfigException;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiHardware;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.List;

/**
 * The Control Hub's built-in IMU. Heading is yaw in degrees, counter-clockwise positive, in [-180, 180], zeroed when the
 * wrapper is created. You must tell it how the hub is mounted (logo and USB directions). The constructor throws a
 * {@link KodiConfigException} if the IMU is missing or fails to start; {@code create} returns null and appends to an
 * error list instead.
 */
public class KodiIMU {
    public static final String DEFAULT_NAME = "imu";

    public IMU imu;
    private int multiplier = 1;

    public KodiIMU(HardwareMap hw,
                   RevHubOrientationOnRobot.LogoFacingDirection logoFacing,
                   RevHubOrientationOnRobot.UsbFacingDirection usbFacing) {
        this(hw, DEFAULT_NAME, logoFacing, usbFacing);
    }

    public KodiIMU(HardwareMap hw, String name,
                   RevHubOrientationOnRobot.LogoFacingDirection logoFacing,
                   RevHubOrientationOnRobot.UsbFacingDirection usbFacing) {
        List<String> errors = new ArrayList<>();
        if (!init(hw, name, logoFacing, usbFacing, errors)) throw new KodiConfigException(errors);
    }

    private KodiIMU() {
    }

    public static KodiIMU create(HardwareMap hw, String name,
                                 RevHubOrientationOnRobot.LogoFacingDirection logoFacing,
                                 RevHubOrientationOnRobot.UsbFacingDirection usbFacing,
                                 List<String> errors) {
        KodiIMU k = new KodiIMU();
        return k.init(hw, name, logoFacing, usbFacing, errors) ? k : null;
    }

    private boolean init(HardwareMap hw, String name,
                         RevHubOrientationOnRobot.LogoFacingDirection logoFacing,
                         RevHubOrientationOnRobot.UsbFacingDirection usbFacing,
                         List<String> errors) {
        if (logoFacing == null || usbFacing == null) {
            errors.add("IMU needs the Control Hub mounting directions (logo facing and USB facing)");
            return false;
        }
        imu = KodiHardware.safeGet(hw, IMU.class, name, "Control Hub IMU", errors);
        if (imu == null) return false;
        try {
            boolean ok = imu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(logoFacing, usbFacing)));
            if (!ok) {
                errors.add("The IMU '" + name + "' failed to initialise (bad hub orientation or hardware fault)");
                return false;
            }
        } catch (RuntimeException e) {
            errors.add("The IMU '" + name + "' threw while initialising: " + e.getMessage());
            return false;
        }
        reset();
        return true;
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
