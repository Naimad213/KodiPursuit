package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.TelemetryCompact;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.util.KodiConfig;
import org.firstinspires.ftc.teamcode.util.Point;
import org.firstinspires.ftc.teamcode.util.PursuitParams;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

/**
 * Everything about a Pinpoint robot that is not the autonomous itself, kept out of the OpMode so the OpMode reads as
 * just its steps. Copy it, then edit {@code describe}: your configuration names, which motors to reverse (run the tuner
 * first) and the Pinpoint pod offsets in millimetres. The constructor builds the robot, creates the subsystems and
 * adds them to the robot (add yours in the same place, most important first); {@code initLoop()} shows the pose,
 * "NOT TUNED" and any setup problem during init; {@code update()} runs the robot and prints at 10 Hz;
 * {@code near()} asks whether the robot is about to stop within a radius of a point (it uses the predicted stop
 * point, so you can start a mechanism while still gliding in); {@code shutdown()} stops everything. The tuner template
 * calls {@code describe} too, so the names live in one place.
 */
public class MyRobotPinpoint {
    public final KodiRobot robot;
    public final KodiPursuit follower;
    public final SampleIntakeSubsystem intake;

    private final TelemetryCompact t;
    private final PursuitParams tuning = new PursuitParams();

    public MyRobotPinpoint(HardwareMap hardwareMap, Telemetry telemetry) {
        robot = describe(hardwareMap, telemetry).build();
        follower = robot.follower();
        t = robot.telemetry();

        intake = new SampleIntakeSubsystem(robot);
        robot.add(intake);
    }

    public static KodiRobot.Builder describe(HardwareMap hardwareMap, Telemetry telemetry) {
        return new KodiRobot.Builder(hardwareMap, telemetry)
                .mecanum("frontLeft", "frontRight", "backLeft", "backRight")
                .reverseMotors(false, true, false, true)
                .pinpoint("pinpoint", -84, -168);
    }

    public void initLoop() {
        if (!t.beginTick()) return;
        robot.printTelemetry();
        KodiConfig.fill(tuning);
        if (!tuning.missing().isEmpty()) t.addData("NOT TUNED", "set " + tuning.missing() + " above 0 (Dashboard)");
        for (String problem : robot.getProblems()) t.addData("Problem", problem);
        t.commitTick();
    }

    public void update() {
        robot.update();
        if (!t.beginTick()) return;
        robot.printTelemetry();
        t.addData("Intake", intake.getState());
        t.commitTick();
    }

    public boolean near(double xMm, double yMm, double radiusMm) {
        Point stop = robot.predictedPose();
        return Math.hypot(stop.x - xMm, stop.y - yMm) < radiusMm;
    }

    public void shutdown() {
        robot.shutdown();
    }
}
