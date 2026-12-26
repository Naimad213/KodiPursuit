package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.kodi.math.KF;
import org.firstinspires.ftc.teamcode.kodi.math.MathUtil;
import org.firstinspires.ftc.teamcode.kodi.math.MotionMath;
import org.firstinspires.ftc.teamcode.kodi.math.OdometryMath;
import org.firstinspires.ftc.teamcode.kodi.math.PursuitMath;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiHardware;
import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.List;
import java.util.concurrent.ScheduledFuture;
import java.util.concurrent.ScheduledThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Localization from a goBILDA Pinpoint, or from two dead wheels plus the Control Hub IMU. Positions are in
 * <b>millimetres</b>, heading in <b>degrees</b> normalised to [0, 360), counter-clockwise positive.
 * <ul>
 *   <li><b>Pinpoint</b> reports millimetres, velocity and its own IMU heading in its own frame (X forward, Y left);
 *       {@code setPinpointForwardIsX} converts pose and velocity to X right / Y forward. The Control Hub IMU is not used.</li>
 *   <li><b>2-wheel</b> reads two encoders from motor ports (ticks / {@link KodiConfig#TICKS_PER_MM}) and the Control Hub
 *       IMU heading; {@code setPodOffsets} corrects off-centre pods, and velocity is the pose change over the measured
 *       time step.</li>
 * </ul>
 * A timer-driven "KodiOdometry" task (a scheduled executor, one update every 10 ms, no sleeping; once the sensor is declared dead it only tries every 10th tick) publishes one immutable
 * {@link MotionState} (pose, raw and Kalman-filtered velocity, predicted stop point) through a volatile reference, so
 * readers always see a consistent snapshot. It runs the pre-update hook first (the wrapper clears hub caches there),
 * publishes nothing while the sensor is still calibrating, and trips {@code isHealthy} after 25 consecutive failed
 * updates; {@code isReady} turns true with the first valid pose.
 */
public class KodiLocalizationHardware implements KodiLocalization {
    public static final int MAX_CONSECUTIVE_FAILURES = 25;
    private static final long UPDATE_PERIOD_MS = 10;
    private static final int UNHEALTHY_TICK_DIVIDER = 10;

    private DcMotorEx verticalEncoder, horizontalEncoder;
    private boolean vReversed, hReversed;
    private KodiIMU imu;
    private GoBildaPinpointDriver pinpoint;
    private Runnable preUpdate;

    private ScheduledThreadPoolExecutor updateExecutor;
    private ScheduledFuture<?> updateTask;
    private int slowTicks;
    private volatile boolean kill = false;
    private volatile boolean ready = false;
    private volatile boolean healthy = true;
    private volatile String lastProblem = "";
    private final AtomicLong updateCount = new AtomicLong();
    private boolean pinpointForwardIsX = false;
    private int failures = 0;

    private static final double MIN_VELOCITY_DT_SEC = 1e-3;

    private volatile MotionState motion = MotionState.still(new Point(0, 0, 0));

    private double filtVx = 0, filtVy = 0;
    private final KF kalmanVx = new KF(0, 0, 0), kalmanVy = new KF(0, 0, 0);
    private boolean kalmanSeeded;
    private long lastMotionNs = 0;
    private final PursuitParams motionParams = new PursuitParams();
    private final double[] conv = new double[2];
    private final double[] glideOut = new double[2];

    private double lastV = 0, lastH = 0, lastHeading = 0;
    private boolean twoWheelPrimed = false;
    private final double[] xy = new double[2];
    private volatile double forwardPodXMM = 0, strafePodYMM = 0;

    public void setPinpointForwardIsX(boolean v) {
        this.pinpointForwardIsX = v;
    }

    public void setPodOffsets(double forwardPodXMM, double strafePodYMM) {
        this.forwardPodXMM = forwardPodXMM;
        this.strafePodYMM = strafePodYMM;
    }

    public long getUpdateCount() {
        return updateCount.get();
    }

    public void setPreUpdate(Runnable preUpdate) {
        this.preUpdate = preUpdate;
    }

    public void init2Wheel(HardwareMap hw, String vEnc, String hEnc, boolean vReversed, boolean hReversed,
                           String imuName,
                           RevHubOrientationOnRobot.LogoFacingDirection logo,
                           RevHubOrientationOnRobot.UsbFacingDirection usb,
                           List<String> errors) {
        DcMotorEx v = KodiHardware.safeGet(hw, DcMotorEx.class, vEnc, "vertical (forward) encoder", errors);
        DcMotorEx h = KodiHardware.safeGet(hw, DcMotorEx.class, hEnc, "horizontal (strafe) encoder", errors);
        KodiIMU i = KodiIMU.create(hw, imuName, logo, usb, errors);
        if (v == null || h == null || i == null) return;

        v.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        h.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        v.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        h.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        verticalEncoder = v;
        horizontalEncoder = h;
        this.vReversed = vReversed;
        this.hReversed = hReversed;
        imu = i;
    }

    public void initPinpoint(HardwareMap hw, String name, double xOffMM, double yOffMM,
                             GoBildaPinpointDriver.EncoderDirection xDir,
                             GoBildaPinpointDriver.EncoderDirection yDir,
                             GoBildaPinpointDriver.GoBildaOdometryPods pods,
                             List<String> errors) {
        GoBildaPinpointDriver p = KodiHardware.safeGet(hw, GoBildaPinpointDriver.class, name, "Pinpoint odometry computer", errors);
        if (p == null) return;
        try {
            p.setOffsets(xOffMM, yOffMM, DistanceUnit.MM);
            p.setEncoderResolution(pods);
            p.setEncoderDirections(xDir, yDir);
            p.resetPosAndIMU();
        } catch (RuntimeException e) {
            errors.add("Pinpoint '" + name + "' failed during setup: " + e.getMessage());
            return;
        }
        pinpoint = p;
    }

    public boolean isConfigured() {
        return pinpoint != null || imu != null;
    }

    @Override
    public void updateLocalization() {
        if (preUpdate != null) preUpdate.run();

        if (pinpoint != null) {
            pinpoint.update();
            GoBildaPinpointDriver.DeviceStatus st = pinpoint.getDeviceStatus();
            if (st != GoBildaPinpointDriver.DeviceStatus.READY && !ready) {
                lastProblem = "Pinpoint status: " + st;
                return;
            }
            if (st != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ && st.name().startsWith("FAULT_")) {
                throw new IllegalStateException("Pinpoint reports " + st);
            }
            MotionMath.fieldFromPinpoint(pinpoint.getPosX(DistanceUnit.MM), pinpoint.getPosY(DistanceUnit.MM),
                    pinpointForwardIsX, conv);
            double x = conv[0], y = conv[1];
            MotionMath.fieldFromPinpoint(pinpoint.getVelX(DistanceUnit.MM), pinpoint.getVelY(DistanceUnit.MM),
                    pinpointForwardIsX, conv);
            publish(x, y, pinpoint.getHeading(AngleUnit.DEGREES), conv[0], conv[1],
                    pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        } else if (imu != null) {
            if (!(KodiConfig.TICKS_PER_MM > 0)) {
                lastProblem = "KodiConfig.TICKS_PER_MM is 0: set it in KodiVisualizer (goBILDA 4-bar pod 19.894)";
                return;
            }
            double heading = imu.getAbsoluteHeading();
            double curV = verticalEncoder.getCurrentPosition() / KodiConfig.TICKS_PER_MM * (vReversed ? -1 : 1);
            double curH = horizontalEncoder.getCurrentPosition() / KodiConfig.TICKS_PER_MM * (hReversed ? -1 : 1);

            if (!twoWheelPrimed) {
                lastV = curV;
                lastH = curH;
                lastHeading = heading;
                twoWheelPrimed = true;
            }
            Point p = motion.pose;
            xy[0] = p.x;
            xy[1] = p.y;
            OdometryMath.updatePose(xy, curV - lastV, curH - lastH, lastHeading, heading, forwardPodXMM, strafePodYMM);
            lastV = curV;
            lastH = curH;
            lastHeading = heading;
            publishFromPoseChange(xy[0], xy[1], heading);
        }
    }

    private void publishFromPoseChange(double x, double y, double headingDeg) {
        long now = System.nanoTime();
        double dt = (now - lastMotionNs) * 1e-9;
        lastMotionNs = now;
        MotionState prev = motion;
        double vx = prev.vx, vy = prev.vy, w = prev.omega;
        if (!ready) {
            vx = 0;
            vy = 0;
            w = 0;
        } else if (dt >= MIN_VELOCITY_DT_SEC) {
            vx = (x - prev.pose.x) / dt;
            vy = (y - prev.pose.y) / dt;
            w = MathUtil.angleDiffDeg(headingDeg, prev.pose.theta) / dt;
        }
        publish(x, y, headingDeg, vx, vy, w);
    }

    private void publish(double x, double y, double headingDeg, double rawVx, double rawVy, double omegaDeg) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingDeg)) {
            throw new IllegalStateException("non-finite pose from sensor");
        }
        Point pose = new Point(x, y, MathUtil.normalizeDeg360(headingDeg));
        rawVx = PursuitMath.finiteOr(rawVx, 0.0);
        rawVy = PursuitMath.finiteOr(rawVy, 0.0);
        omegaDeg = PursuitMath.finiteOr(omegaDeg, 0.0);

        KodiConfig.fill(motionParams);
        if (motionParams.kalmanQ > 0 && motionParams.kalmanR > 0) {
            if (!kalmanSeeded) {
                kalmanVx.reset(rawVx);
                kalmanVy.reset(rawVy);
                kalmanSeeded = true;
            }
            kalmanVx.setNoise(motionParams.kalmanQ, motionParams.kalmanR);
            kalmanVy.setNoise(motionParams.kalmanQ, motionParams.kalmanR);
            filtVx = kalmanVx.update(rawVx);
            filtVy = kalmanVy.update(rawVy);
        } else {
            kalmanSeeded = false;
            filtVx = rawVx;
            filtVy = rawVy;
        }
        MotionMath.glide(pose.x, pose.y, pose.theta, filtVx, filtVy,
                motionParams.glideDecelFwd, motionParams.glideDecelStrafe, glideOut);

        motion = new MotionState(pose, rawVx, rawVy, omegaDeg, filtVx, filtVy,
                new Point(glideOut[0], glideOut[1], pose.theta));
        ready = true;
        updateCount.incrementAndGet();
    }

    @Override
    public void startOdometry() {
        if (updateTask != null && !updateTask.isDone()) return;
        if (!isConfigured()) {
            healthy = false;
            lastProblem = "no localization hardware configured";
            return;
        }

        kill = false;
        failures = 0;
        healthy = true;
        slowTicks = 0;
        updateExecutor = new ScheduledThreadPoolExecutor(1, r -> {
            Thread t = new Thread(r, "KodiOdometry");
            t.setDaemon(true);
            t.setPriority(Thread.MAX_PRIORITY);
            return t;
        });
        updateExecutor.setRemoveOnCancelPolicy(true);
        updateTask = updateExecutor.scheduleWithFixedDelay(() -> {
            if (kill) return;
            if (!healthy && ++slowTicks < UNHEALTHY_TICK_DIVIDER) return;
            slowTicks = 0;
            try {
                updateLocalization();
                failures = 0;
            } catch (Throwable e) {
                lastProblem = e.getClass().getSimpleName() + ": " + e.getMessage();
                if (e instanceof Error || ++failures >= MAX_CONSECUTIVE_FAILURES) healthy = false;
            }
        }, 0, UPDATE_PERIOD_MS, TimeUnit.MILLISECONDS);
    }

    @Override
    public void killLocalizationThread() {
        kill = true;
        if (updateTask != null) updateTask.cancel(false);
        if (updateExecutor != null) updateExecutor.shutdownNow();
    }

    @Override
    public Point getLocAsPoint() {
        return motion.pose;
    }

    @Override
    public MotionState getMotion() {
        return motion;
    }

    @Override
    public boolean isReady() {
        return ready;
    }

    @Override
    public boolean isHealthy() {
        return healthy && (updateTask == null || !updateTask.isDone() || kill);
    }

    public String getLastProblem() {
        return lastProblem;
    }

    @Override
    public void printTelemetry(Telemetry telemetry) {
        MotionState m = motion;
        Point p = m.pose;
        String kind = pinpoint != null ? "Pinpoint" : (imu != null ? "2-wheel + IMU" : "NOT CONFIGURED");
        telemetry.addData("Localization", kind
                + (ready ? "" : " (waiting for first pose)")
                + (healthy ? "" : " - FAULT: " + lastProblem));
        telemetry.addData("X (mm)", "%.1f", p.x);
        telemetry.addData("Y (mm)", "%.1f", p.y);
        telemetry.addData("Heading (deg)", "%.1f", p.theta);
        telemetry.addData("Speed (mm/s)", "%.0f", m.speed());
        telemetry.addData("Predicted stop (mm)", "%.0f, %.0f", m.predicted.x, m.predicted.y);
    }
}
