package org.firstinspires.ftc.teamcode.templates;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.builders.DriveConstants;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import org.firstinspires.ftc.teamcode.kodi.builders.PinpointConstants;
import org.firstinspires.ftc.teamcode.kodi.builders.TwoWheelConstants;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | ctors/setConstants/builder (L72-L122): add start-pose ctor and typed-nonzero config helpers; drop createRobot.
 * - 2026-12-28 | 30f90b0 | test | update (L128-L139): add update(Runnable) hook for extra OpMode telemetry inside 10 Hz frame.
 */

/**
 * Everything about your robot that is not the autonomous itself, so that your OpModes only contain their steps. Copy it
 * into your TeamCode and edit it once; the auto and the tuner both build the robot from here, so a name is never typed
 * twice. It has two halves.
 * <p>The top half is plain data. {@code driveConstants} lists your four drive motors by their configuration name and
 * says which ones to reverse (the tuner's motor test tells you). {@code pinpointConstants} is for a goBILDA Pinpoint:
 * its configuration name and where its two pods sit, in millimetres. {@code twoWheelConstants} is for two dead wheels
 * plus the Control Hub IMU: the two encoder names, how the Control Hub is mounted, which way each encoder counts and
 * the pod offsets in millimetres (also set {@code KodiConfig.TICKS_PER_MM} for your wheels). {@code builder(...)} joins
 * the drivetrain with one localizer. To use two dead wheels instead of a Pinpoint, change the one line
 * {@code .localizer(pinpointConstants)} to {@code .localizer(twoWheelConstants)}; the library works out the rest.
 * <p>{@code setConstants()} is where your tuned numbers go, typed once: the arguments of {@code applyPursuitConstants}
 * are max power, acceleration and brake distance for strafe ({@code h}), forward ({@code v}) and rotation ({@code r}),
 * those of {@code applyTolerance} are the position tolerance, heading tolerance and the lookaheads {@code targetR} and
 * {@code targetT}. They ship as zeros so that an untuned robot cannot move. A zero here means "not typed": it leaves the
 * value {@code KodiConfig} already has (for example one tuned live in KodiVisualizer), while a nonzero number is applied
 * every time the robot is built and so replaces a live edit. {@code builder(...)} calls it.
 * <p>The bottom half is what your OpMode calls. The constructor builds the {@link KodiRobot}, creates your subsystems
 * and adds them (add yours in the same place; the lowest id runs first). The longer constructor also takes a start pose,
 * which only places the robot on the KodiVisualizer field and does not move the odometry. {@code initLoop()} shows the init screen,
 * {@code update()} runs the robot and prints telemetry at 10 Hz ({@code update(extraTelemetry)} also runs your
 * {@code robot.addData(...)} and similar calls inside that same frame), {@code near()} says whether the robot is about to stop
 * within a radius of a point (so a mechanism can start while the robot is still gliding in), and {@code shutdown()}
 * stops every mechanism and then the robot.
 */
public class MyRobot {
    public static DriveConstants driveConstants = new DriveConstants()
            .frontLeft("frontLeft", false)
            .frontRight("frontRight", true)
            .backLeft("backLeft", false)
            .backRight("backRight", true);

    public static PinpointConstants pinpointConstants = new PinpointConstants()
            .hardwareMapName("pinpoint")
            .forwardPodX(-84)
            .strafePodY(-168);

    public static TwoWheelConstants twoWheelConstants = new TwoWheelConstants()
            .verticalEncoder("verticalEncoder")
            .horizontalEncoder("horizontalEncoder")
            .hubOrientation(RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)
            .encoderDirections(false, false)
            .podOffsets(0, -120);

    public final KodiRobot robot;
    public final KodiPursuit follower;
    public final Intake intake;

    private final Telemetry telemetry;

    public MyRobot(HardwareMap hardwareMap, Telemetry telemetry) {
        this(builder(hardwareMap, telemetry), telemetry);
    }

    public MyRobot(HardwareMap hardwareMap, Telemetry telemetry,
                   double startXMm, double startYMm, double startHeadingDegrees) {
        this(builder(hardwareMap, telemetry).startPose(startXMm, startYMm, startHeadingDegrees), telemetry);
    }

    private MyRobot(KodiRobot.Builder builder, Telemetry telemetry) {
        this.telemetry = telemetry;
        robot = builder.build();
        follower = robot.follower();

        intake = new Intake(robot);
        robot.add(intake);
    }

    public static void setConstants() {
        applyPursuitConstants(
                0, 0, 0,
                0, 0, 0,
                0, 0, 0);
        applyTolerance(0, 0, 0, 0);
    }

    public static void applyPursuitConstants(double hV, double hA, double hBr,
                                             double vV, double vA, double vBr,
                                             double rV, double rA, double rBr) {
        KodiConfig.setPursuitConstants(
                typedOr(hV, KodiConfig.hV), typedOr(hA, KodiConfig.hA), typedOr(hBr, KodiConfig.hBr),
                typedOr(vV, KodiConfig.vV), typedOr(vA, KodiConfig.vA), typedOr(vBr, KodiConfig.vBr),
                typedOr(rV, KodiConfig.rV), typedOr(rA, KodiConfig.rA), typedOr(rBr, KodiConfig.rBr));
    }

    public static void applyTolerance(double toleranceXY, double toleranceR, double targetR, double targetT) {
        KodiConfig.setTolerance(
                typedOr(toleranceXY, KodiConfig.toleranceXY), typedOr(toleranceR, KodiConfig.toleranceR),
                typedOr(targetR, KodiConfig.targetR), typedOr(targetT, KodiConfig.targetT));
    }

    private static double typedOr(double typed, double current) {
        return typed != 0 ? typed : current;
    }

    public static KodiRobot.Builder builder(HardwareMap hardwareMap, Telemetry telemetry) {
        setConstants();
        return new KodiRobot.Builder(hardwareMap, telemetry)
                .drive(driveConstants)
                .localizer(pinpointConstants);
    }

    public void initLoop() {
        robot.initLoop();
    }

    public void update() {
        update(null);
    }

    public void update(Runnable extraTelemetry) {
        robot.update();
        if (!robot.telemetryDue()) return;
        robot.printTelemetry();
        intake.addTelemetry(telemetry);
        if (extraTelemetry != null) extraTelemetry.run();
        robot.sendTelemetry();
    }

    public boolean near(double xMm, double yMm, double radiusMm) {
        return robot.near(xMm, yMm, radiusMm);
    }

    public void shutdown() {
        intake.stop();
        robot.shutdown();
    }
}
