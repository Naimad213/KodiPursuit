package org.firstinspires.ftc.teamcode.kodi.builders;

import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

/**
 * A goBILDA Pinpoint as one chainable object. Distances are in millimetres:
 * {@code forwardPodX} is the sideways offset of the forward (X) pod from the robot's centre of rotation (positive =
 * left, negative = right, matching {@code GoBildaPinpointDriver.setOffsets}) and {@code strafePodY} is the forward/back
 * offset of the strafe (Y) pod (positive = forward, negative = back). The defaults are the device name "pinpoint", the
 * 4-bar pods, both encoders counting forward, offsets of 0, and {@code forwardIsX(true)} (Pinpoint mounted with its +X
 * axis pointing to the front of the robot; set {@code false} only if mounted rotated 90 degrees with +X pointing right).
 * Hand it to {@code KodiRobot.Builder.localizer(...)}.
 */
public final class PinpointConstants {
    public String name = "pinpoint";
    public double forwardPodXMm, strafePodYMm;
    public GoBildaPinpointDriver.GoBildaOdometryPods pods = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public GoBildaPinpointDriver.EncoderDirection forwardDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public GoBildaPinpointDriver.EncoderDirection strafeDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public boolean forwardIsX = true;

    public PinpointConstants hardwareMapName(String configurationName) {
        name = configurationName;
        return this;
    }

    public PinpointConstants forwardPodX(double mm) {
        forwardPodXMm = mm;
        return this;
    }

    public PinpointConstants strafePodY(double mm) {
        strafePodYMm = mm;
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
