package org.firstinspires.ftc.teamcode.kodi.builders;

import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

/**
 * A goBILDA Pinpoint as one chainable object. Distances are in millimetres:
 * {@code strafePodX} and {@code forwardPodY} are the offsets of the two pods from the robot's centre of rotation exactly
 * as the goBILDA Pinpoint documentation defines them (they are the two numbers the driver's {@code setOffsets} takes).
 * The defaults are the device name "pinpoint", the 4-bar pods, both encoders counting forward and offsets of 0;
 * {@code forwardIsX(true)} is for a Pinpoint mounted so that its own X axis points to the front of the robot. Hand it to
 * {@code KodiRobot.Builder.localizer(...)}.
 */
public final class PinpointConstants {
    public String name = "pinpoint";
   public double strafePodXMm, forwardPodYMm;
    public GoBildaPinpointDriver.GoBildaOdometryPods pods = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public GoBildaPinpointDriver.EncoderDirection forwardDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public GoBildaPinpointDriver.EncoderDirection strafeDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public boolean forwardIsX = false;

    public PinpointConstants hardwareMapName(String configurationName) {
        name = configurationName;
        return this;
    }

    public PinpointConstants strafePodX(double mm) {
        strafePodXMm = mm;
        return this;
    }

    public PinpointConstants forwardPodY(double mm) {
        forwardPodYMm = mm;
        return this;
    }

    public PinpointConstants encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods odometryPods) {
        pods = odometryPods;
        return this;
    }

    public PinpointConstants forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection direction) {
        forwardDirection = direction;
        return this;
    }

    public PinpointConstants strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection direction) {
        strafeDirection = direction;
        return this;
    }

    public PinpointConstants forwardIsX(boolean value) {
        forwardIsX = value;
        return this;
    }
}
