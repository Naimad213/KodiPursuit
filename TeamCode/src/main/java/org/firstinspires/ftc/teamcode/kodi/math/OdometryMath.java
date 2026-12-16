package org.firstinspires.ftc.teamcode.kodi.math;

/**
 * Pure dead-wheel integration maths (no FTC classes) so the frame conventions can be unit-tested. The robot frame is
 * x = strafe right, y = forward; field heading is degrees, counter-clockwise positive, starting along field +Y. The
 * overload with pod offsets removes what a turn alone makes an off-centre pod feel (forward pod: sideways offset,
 * positive to the right; strafe pod: forward offset, positive to the front), so turning in place does not move the pose.
 */
public final class OdometryMath {
    private OdometryMath() {
    }

    public static void updatePose(double[] pose, double forward, double strafe,
                                 double prevHeadingDeg, double headingDeg) {
        double mid = prevHeadingDeg + MathUtil.angleDiffDeg(headingDeg, prevHeadingDeg) * 0.5;
        double h = Math.toRadians(mid);
        double c = Math.cos(h), s = Math.sin(h);
        pose[0] += strafe * c - forward * s;
        pose[1] += strafe * s + forward * c;
    }

    public static void updatePose(double[] pose, double forward, double strafe,
                                 double prevHeadingDeg, double headingDeg,
                                 double forwardPodXMM, double strafePodYMM) {
        double dTheta = Math.toRadians(MathUtil.angleDiffDeg(headingDeg, prevHeadingDeg));
        updatePose(pose, forward - dTheta * forwardPodXMM, strafe + dTheta * strafePodYMM,
                prevHeadingDeg, headingDeg);
    }
}
