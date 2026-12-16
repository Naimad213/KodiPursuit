package org.firstinspires.ftc.teamcode.kodi.builders;

import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * Two dead wheels plus the Control Hub IMU as one chainable object:
 * {@code verticalEncoder} / {@code horizontalEncoder} are the configuration names of the two encoders (motor ports),
 * {@code hubOrientation} says how the Control Hub is mounted (logo and USB facing), {@code encoderDirections} flips a
 * wheel that counts backwards, and {@code podOffsets} are the millimetre offsets of the pods from the centre of
 * rotation. {@code KodiConfig.TICKS_PER_MM} must be set for your wheels (it starts at 0 so nothing drives by surprise).
 * Hand it to {@code KodiRobot.Builder.localizer(...)}; a missing name or hub orientation is reported instead of crashing.
 */
public final class TwoWheelConstants {
   public String verticalName, horizontalName;
    public RevHubOrientationOnRobot.LogoFacingDirection logo;
    public RevHubOrientationOnRobot.UsbFacingDirection usb;
   public boolean verticalReversed, horizontalReversed;
   public double forwardPodXMm, strafePodYMm;
    public String imuName;

    public TwoWheelConstants verticalEncoder(String configurationName) {
        verticalName = configurationName;
        return this;
    }

    public TwoWheelConstants horizontalEncoder(String configurationName) {
        horizontalName = configurationName;
        return this;
    }

    public TwoWheelConstants hubOrientation(RevHubOrientationOnRobot.LogoFacingDirection logoFacing,
                                            RevHubOrientationOnRobot.UsbFacingDirection usbFacing) {
        logo = logoFacing;
        usb = usbFacing;
        return this;
    }

    public TwoWheelConstants encoderDirections(boolean verticalIsReversed, boolean horizontalIsReversed) {
        verticalReversed = verticalIsReversed;
        horizontalReversed = horizontalIsReversed;
        return this;
    }

    public TwoWheelConstants podOffsets(double forwardPodXMillimetres, double strafePodYMillimetres) {
        forwardPodXMm = forwardPodXMillimetres;
        strafePodYMm = strafePodYMillimetres;
        return this;
    }

    public TwoWheelConstants imuName(String configurationName) {
        imuName = configurationName;
        return this;
    }
}
