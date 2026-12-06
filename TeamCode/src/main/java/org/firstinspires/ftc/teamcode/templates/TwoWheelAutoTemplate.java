package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * A beginner autonomous for a robot with two dead wheels and the Control Hub IMU.
 * The whole autonomous is the {@code step} chain in the loop: each {@code if} says "when this is true, do that and move
 * on to the next step". Units are millimetres and degrees; the robot starts at (0, 0) facing 0. Step by step: drive to
 * the pickup spot (the intake starts while the robot is still gliding in, thanks to {@code near}), wait 1.5 s, drive
 * to the scoring spot, spit the piece out for 0.8 s, stop. Copy this file into your own TeamCode, delete
 * {@code @Disabled}, change the numbers and the steps. All setup (names, motor directions, subsystems, telemetry)
 * lives in {@link MyRobotTwoWheel}, and nothing here moves until the pursuit values are set above 0.
 */
@Disabled
@Autonomous(name = "Kodi Auto (2-wheel + IMU)", group = "Kodi")
public class TwoWheelAutoTemplate extends LinearOpMode {
    private static final int GO_TO_PICKUP = 0;
    private static final int WAIT_FOR_PIECE = 1;
    private static final int GO_TO_SCORE = 2;
    private static final int RELEASE = 3;
    private static final int DONE = 4;

    @Override
    public void runOpMode() {
        MyRobotTwoWheel bot = new MyRobotTwoWheel(hardwareMap, telemetry);
        ElapsedTime timer = new ElapsedTime();

        while (!isStarted() && !isStopRequested()) {
            bot.initLoop();
            sleep(20);
        }

        int step = GO_TO_PICKUP;
        if (opModeIsActive()) bot.follower.goTo(600, 600, 90).execute();

        while (opModeIsActive() && step != DONE) {
            bot.update();

            if (step == GO_TO_PICKUP) {
                if (bot.near(600, 600, 150)) bot.intake.setState(SampleIntakeSubsystem.State.IN);
                if (bot.follower.finished()) {
                    timer.reset();
                    step = WAIT_FOR_PIECE;
                }
            } else if (step == WAIT_FOR_PIECE) {
                if (timer.seconds() > 1.5) {
                    bot.intake.setState(SampleIntakeSubsystem.State.OFF);
                    bot.follower.goTo(0, 1200, 0).execute();
                    step = GO_TO_SCORE;
                }
            } else if (step == GO_TO_SCORE) {
                if (bot.follower.finished()) {
                    bot.intake.setState(SampleIntakeSubsystem.State.OUT);
                    timer.reset();
                    step = RELEASE;
                }
            } else if (step == RELEASE) {
                if (timer.seconds() > 0.8) {
                    bot.intake.setState(SampleIntakeSubsystem.State.OFF);
                    step = DONE;
                }
            }
            sleep(5);
        }
        bot.shutdown();
    }
}
