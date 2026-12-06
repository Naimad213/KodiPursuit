package org.firstinspires.ftc.teamcode.templates.advanced;

import static org.firstinspires.ftc.teamcode.command.Commands.sequence;
import static org.firstinspires.ftc.teamcode.command.Commands.timeout;
import static org.firstinspires.ftc.teamcode.command.Commands.waitSeconds;
import static org.firstinspires.ftc.teamcode.command.Commands.waitUntil;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.Trigger;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.util.Point;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

/**
 * The Level 2 autonomous (commands, requirements and triggers) used by {@code AdvancedAutoTemplate}. Units are
 * millimetres and degrees, with the robot starting at (0, 0) facing 0. {@link #drive} chains the path: go to the
 * pickup spot, wait for the intake to fill (but never longer than 2.5 s), go to the scoring spot, wait a moment.
 * It owns no subsystem, so the intake is free to be driven by two {@link Trigger}s that watch the robot's
 * predicted stop point ({@code robot.predictedPose()}): {@link #pickupTrigger} starts the intake while the robot
 * is still gliding into the pickup spot and {@link #scoreTrigger} starts releasing the piece while it glides
 * into the scoring spot, so neither waits for the robot to stop.
 */
public final class AdvancedAutoRoutine {
    private AdvancedAutoRoutine() {
    }

    public static final double PICKUP_X_MM = 600;
    public static final double PICKUP_Y_MM = 600;
    public static final double SCORE_X_MM = 0;
    public static final double SCORE_Y_MM = 1200;
    public static final double TRIGGER_RADIUS_MM = 100;

    public static Command drive(KodiRobot robot, AdvancedIntakeSubsystem intake) {
        KodiPursuit follower = robot.follower();
        Command toPickup = follower.goTo(PICKUP_X_MM, PICKUP_Y_MM, 90).asCommand();
        Command toScore = follower.goTo(SCORE_X_MM, SCORE_Y_MM, 0).asCommand();
        return sequence(
                toPickup,
                timeout(waitUntil(intake::isFull), 2.5),
                toScore,
                waitSeconds(0.8));
    }

    public static Trigger pickupTrigger(KodiRobot robot, AdvancedIntakeSubsystem intake) {
        return new Trigger(() -> predictedNear(robot, PICKUP_X_MM, PICKUP_Y_MM))
                .onRising(intake.intakeFor(2.5));
    }

    public static Trigger scoreTrigger(KodiRobot robot, AdvancedIntakeSubsystem intake) {
        return new Trigger(() -> predictedNear(robot, SCORE_X_MM, SCORE_Y_MM))
                .onRising(intake.reverseFor(0.6));
    }

    private static boolean predictedNear(KodiRobot robot, double xMm, double yMm) {
        Point stop = robot.predictedPose();
        return Math.hypot(stop.x - xMm, stop.y - yMm) < TRIGGER_RADIUS_MM;
    }
}
