package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | TeleOpTemplate/runOpMode/deadzone (L22-L70): new beginner field-centric TeleOp template with auto-cancel and intake.
 * - 2026-12-29 | pre-release | pre-release | runOpMode: use bot.kodiPursuit.
 */

/**
 * A beginner TeleOp for the robot described in {@link MyRobot}: copy it into your own TeamCode and delete
 * {@code @Disabled}. Controls on gamepad 1: the left stick drives (field-centric: pushing it forward always drives the
 * way the robot faced when odometry started), the right stick turns (right = clockwise), the right bumper collects, the
 * left bumper ejects and the intake stops when neither is held. Press {@code a} with the sticks at rest to drive by
 * itself back to (0, 0) facing 0; touching a stick cancels that path and gives you the robot back. Stick values under
 * 0.1 count as 0. The path needs tuned pursuit values (see {@code setConstants()} in {@link MyRobot}); manual driving
 * does not. Setup problems are listed on the Driver Station. The loop is inside {@code try / finally}, so the robot is
 * shut down even if something throws.
 */
@Disabled
@TeleOp(name = "Kodi TeleOp", group = "Kodi")
public class TeleOpTemplate extends LinearOpMode {
    private static final double DEADZONE = 0.1;

    @Override
    public void runOpMode() {
        MyRobot bot = new MyRobot(hardwareMap, telemetry);
        Runnable extraTelemetry = () -> bot.robot.addBoolean("Auto driving", bot.kodiPursuit.busy());
        try {
            while (opModeInInit()) {
                bot.initLoop();
            }

            boolean aWasPressed = gamepad1.a;
            while (opModeIsActive()) {
                double x = deadzone(gamepad1.left_stick_x);
                double y = deadzone(-gamepad1.left_stick_y);
                double turn = deadzone(gamepad1.right_stick_x);
                boolean sticksMoved = x != 0 || y != 0 || turn != 0;
                boolean aPressed = gamepad1.a;

                if (sticksMoved && bot.kodiPursuit.busy()) {
                    bot.kodiPursuit.kill();
                } else if (aPressed && !aWasPressed && !gamepad1.start && !sticksMoved && !bot.kodiPursuit.busy()) {
                    bot.kodiPursuit.goTo(0, 0, 0).execute();
                }
                aWasPressed = aPressed;
                bot.robot.driveFieldCentric(x, y, turn);

                if (gamepad1.right_bumper) {
                    bot.intake.collect();
                } else if (gamepad1.left_bumper) {
                    bot.intake.eject();
                } else {
                    bot.intake.stop();
                }

                bot.update(extraTelemetry);
            }
        } finally {
            bot.shutdown();
        }
    }

    private static double deadzone(double stick) {
        return Math.abs(stick) < DEADZONE ? 0.0 : stick;
    }
}
