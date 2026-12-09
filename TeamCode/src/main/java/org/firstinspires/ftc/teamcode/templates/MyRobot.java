package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.TelemetryCompact;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

/**
 * Everything about your robot that is not the autonomous itself, kept out of the OpMode so the OpMode reads as just its
 * steps. Copy it, set {@link #LOCALIZATION} to {@code PINPOINT} or {@code TWO_WHEEL} (two dead wheels + the Control Hub
 * IMU), and edit {@code describe}: your configuration names, which motors to reverse (run the tuner first) and the case
 * for your localization (Pinpoint pod offsets in millimetres; or the two encoder names, the way the Control Hub is
 * mounted, which way each encoder counts and the pod offsets in millimetres, and set {@code KodiConfig.TICKS_PER_MM}
 * for your wheels). The constructor builds the {@link KodiRobot}, creates your subsystems and adds them to it (add yours
 * in the same place; the lowest id runs first). {@code initLoop()} shows the init screen, {@code update()} runs the robot
 * and prints at 10 Hz, {@code near()} asks whether the robot is about to stop within a radius of a point (it uses the
 * predicted stop point, so you can start a mechanism while still gliding in), and {@code shutdown()} turns every
 * mechanism off and stops everything. The tuner template calls {@code describe} too, so the names live in one place.
 */
public class MyRobot {
    public enum Localization { PINPOINT, TWO_WHEEL }

    public static final Localization LOCALIZATION = Localization.PINPOINT;

    public final KodiRobot robot;
    public final KodiPursuit follower;
    public final SampleIntakeSubsystem intake;

    private final TelemetryCompact t;

    public MyRobot(HardwareMap hardwareMap, Telemetry telemetry) {
        robot = describe(hardwareMap, telemetry).build();
        follower = robot.follower();
        t = robot.telemetry();

        intake = new SampleIntakeSubsystem(robot);
        robot.add(intake);
    }

    public static KodiRobot.Builder describe(HardwareMap hardwareMap, Telemetry telemetry) {
        KodiRobot.Builder builder = new KodiRobot.Builder(hardwareMap, telemetry)
                .mecanum("frontLeft", "frontRight", "backLeft", "backRight")
                .reverseMotors(false, true, false, true);

        switch (LOCALIZATION) {
            case PINPOINT:
                builder.pinpoint("pinpoint", -84, -168);
                break;
            case TWO_WHEEL:
                builder.twoWheel("verticalEncoder", "horizontalEncoder",
                                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)
                        .encoderDirections(false, false)
                        .podOffsets(0, -120);
                break;
        }
        return builder;
    }

    public void initLoop() {
        robot.initLoop();
    }

    public void update() {
        robot.update();
        if (!t.beginTick()) return;
        robot.printTelemetry();
        t.addData("Intake", intake.getState());
        t.commitTick();
    }

    public boolean near(double xMm, double yMm, double radiusMm) {
        return robot.near(xMm, yMm, radiusMm);
    }

    public void shutdown() {
        intake.setState(SampleIntakeSubsystem.State.OFF);
        robot.shutdown();
    }
}
