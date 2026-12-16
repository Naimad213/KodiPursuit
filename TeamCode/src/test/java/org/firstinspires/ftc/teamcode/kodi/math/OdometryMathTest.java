package org.firstinspires.ftc.teamcode.kodi.math;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/**
 * Checks dead-wheel integration against a finely simulated truth, including turning in place and driving while turning
 * with off-centre pods.
 */
public class OdometryMathTest {
    @Test
    public void forwardAtHeading90MovesTowardsMinusX() {
        double[] p = {0, 0};
        OdometryMath.updatePose(p, 100, 0, 90, 90);
        assertEquals(-100, p[0], 1e-9);
        assertEquals(0, p[1], 1e-9);
    }

    @Test
    public void strafeRightAtHeading0MovesTowardsPlusX() {
        double[] p = {0, 0};
        OdometryMath.updatePose(p, 0, 100, 0, 0);
        assertEquals(100, p[0], 1e-9);
        assertEquals(0, p[1], 1e-9);
    }

    @Test
    public void odometryMatchesTruthWhileDrivingFieldCentricAndTurning() {
        double dt = 0.005;
        double truthX = 0, truthY = 0, heading = 20;
        double[] odo = {0, 0};
        double[] robot = new double[2];

        for (int i = 0; i < 400; i++) {
            double prevHeading = heading;
            PursuitMath.fieldToRobot(600 * Math.cos(Math.toRadians(35)), 600 * Math.sin(Math.toRadians(35)),
                    heading, robot);
            double strafe = robot[0] * dt, forward = robot[1] * dt;

            double h = heading;
            for (int k = 0; k < 20; k++) {
                double hn = h + 90 * dt / 20;
                double hm = Math.toRadians((h + hn) / 2);
                double s = strafe / 20, f = forward / 20;
                truthX += s * Math.cos(hm) - f * Math.sin(hm);
                truthY += s * Math.sin(hm) + f * Math.cos(hm);
                h = hn;
            }
            heading = h;
            OdometryMath.updatePose(odo, forward, strafe, prevHeading, heading);
        }
        assertEquals(truthX, odo[0], 0.5);
        assertEquals(truthY, odo[1], 0.5);
        assertEquals(1200 * Math.cos(Math.toRadians(35)), truthX, 5);
        assertEquals(1200 * Math.sin(Math.toRadians(35)), truthY, 5);
    }

    @Test
    public void podOffsetsCancelRotationInPlace() {
        double forwardPodX = 60, strafePodY = -90;
        double[] withOffsets = {0, 0};
        double[] without = {0, 0};
        double heading = 0;
        for (int i = 0; i < 180; i++) {
            double prev = heading;
            heading += 0.5;
            double dTheta = Math.toRadians(heading - prev);
            double forwardReading = dTheta * forwardPodX;
            double strafeReading = -dTheta * strafePodY;
            OdometryMath.updatePose(withOffsets, forwardReading, strafeReading, prev, heading, forwardPodX, strafePodY);
            OdometryMath.updatePose(without, forwardReading, strafeReading, prev, heading);
        }
        assertEquals(0, withOffsets[0], 1e-6);
        assertEquals(0, withOffsets[1], 1e-6);
        org.junit.Assert.assertTrue(Math.hypot(without[0], without[1]) > 20);
    }

    @Test
    public void podOffsetsKeepRealMotionWhileTurning() {
        double forwardPodX = -70, strafePodY = 40;
        double dt = 0.005, heading = 10;
        double truthX = 0, truthY = 0;
        double[] odo = {0, 0};
        for (int i = 0; i < 400; i++) {
            double prev = heading;
            heading += 120 * dt;
            double dTheta = Math.toRadians(heading - prev);
            double centreForward = 500 * dt, centreStrafe = 200 * dt;
            double hm = Math.toRadians((prev + heading) / 2);
            truthX += centreStrafe * Math.cos(hm) - centreForward * Math.sin(hm);
            truthY += centreStrafe * Math.sin(hm) + centreForward * Math.cos(hm);
            double forwardReading = centreForward + dTheta * forwardPodX;
            double strafeReading = centreStrafe - dTheta * strafePodY;
            OdometryMath.updatePose(odo, forwardReading, strafeReading, prev, heading, forwardPodX, strafePodY);
        }
        assertEquals(truthX, odo[0], 1e-6);
        assertEquals(truthY, odo[1], 1e-6);
    }
}
