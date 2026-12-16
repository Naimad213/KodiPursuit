package org.firstinspires.ftc.teamcode.templates;

import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.builders.DriveConstants;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import org.firstinspires.ftc.teamcode.kodi.builders.PinpointConstants;
import org.firstinspires.ftc.teamcode.kodi.builders.TwoWheelConstants;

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
 * <p>The bottom half is what your OpMode calls. The constructor builds the {@link KodiRobot}, creates your subsystems
 * and adds them (add yours in the same place; the lowest id runs first). {@code initLoop()} shows the init screen,
 * {@code update()} runs the robot and prints telemetry at 10 Hz, {@code near()} says whether the robot is about to stop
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
            .strafePodX(-84)
            .forwardPodY(-168);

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
        this.telemetry = telemetry;
        robot = builder(hardwareMap, telemetry).build();
        follower = robot.follower();

        intake = new Intake(robot);
        robot.add(intake);
    }

    public static KodiRobot.Builder builder(HardwareMap hardwareMap, Telemetry telemetry) {
        return new KodiRobot.Builder(hardwareMap, telemetry)
                .drive(driveConstants)
                .localizer(pinpointConstants);
    }

    public static KodiRobot createRobot(HardwareMap hardwareMap, Telemetry telemetry) {
        return builder(hardwareMap, telemetry).build();
    }

    public void initLoop() {
        robot.initLoop();
    }

    public void update() {
        robot.update();
        if (!robot.telemetryDue()) return;
        robot.printTelemetry();
        intake.addTelemetry(telemetry);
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
