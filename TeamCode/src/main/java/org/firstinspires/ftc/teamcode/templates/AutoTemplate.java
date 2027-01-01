package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | runOpMode: use bot.kodiPursuit.
 * - 2027-01-01 | bughunt-fixes | test | runOpMode: drive not FINISHED -> stop intake, end auto.
 * - 2027-01-01 | pre-release | pre-release | runOpMode (L49-L83): re-check NOT_TUNED inside finished() to fix TOCTOU race.
 */

/**
 * A beginner autonomous for either robot (Pinpoint or two dead wheels + IMU; the choice is the {@code .localizer(...)} line in {@link MyRobot}).
 * The whole autonomous is the {@code switch (step)} in the loop: each {@code case} is one step, says what to do while it
 * lasts, and changes {@code step} when it is done. Units are millimetres and degrees; the robot starts at (0, 0) facing 0.
 * Step by step: drive to the pickup spot (the intake starts while the robot is still gliding in, thanks to {@code near}),
 * wait 1.5 s, drive to the scoring spot, spit the piece out for 0.8 s, stop. A drive that does not end in FINISHED
 * (timed out, localization lost, killed) stops the intake and ends the autonomous. Copy this file into your own TeamCode,
 * delete {@code @Disabled}, change the numbers and the cases. All setup lives in {@link MyRobot}, and nothing here moves
 * until the pursuit values are set above 0: until then the steps wait and the Driver Station says which values are
 * missing. The loop is inside {@code try / finally}, so the robot is shut down even if something throws.
 */
@Disabled
@Autonomous(name = "Kodi Auto", group = "Kodi")
public class AutoTemplate extends LinearOpMode {
    private enum Step { GO_TO_PICKUP, WAIT_FOR_PIECE, GO_TO_SCORE, RELEASE, DONE }

    @Override
    public void runOpMode() {
        MyRobot bot = new MyRobot(hardwareMap, telemetry);
        ElapsedTime timer = new ElapsedTime();
        try {
            while (opModeInInit()) {
                bot.initLoop();
            }

            Step step = Step.GO_TO_PICKUP;
            if (opModeIsActive()) bot.kodiPursuit.goTo(600, 600, 90).execute();

            while (opModeIsActive() && step != Step.DONE) {
                bot.update();

                if (bot.kodiPursuit.status() == PathStatus.NOT_TUNED) continue;

                switch (step) {
                    case GO_TO_PICKUP:
                        if (bot.near(600, 600, 150)) bot.intake.collect();
                        if (bot.kodiPursuit.finished()) {
                            PathStatus st = bot.kodiPursuit.status();
                            if (st == PathStatus.NOT_TUNED) break;
                            if (st != PathStatus.FINISHED) {
                                bot.intake.stop();
                                step = Step.DONE;
                                break;
                            }
                            timer.reset();
                            step = Step.WAIT_FOR_PIECE;
                        }
                        break;

                    case WAIT_FOR_PIECE:
                        if (timer.seconds() > 1.5) {
                            bot.intake.stop();
                            bot.kodiPursuit.goTo(0, 1200, 0).execute();
                            step = Step.GO_TO_SCORE;
                        }
                        break;

                    case GO_TO_SCORE:
                        if (bot.kodiPursuit.finished()) {
                            PathStatus st = bot.kodiPursuit.status();
                            if (st == PathStatus.NOT_TUNED) break;
                            if (st != PathStatus.FINISHED) {
                                bot.intake.stop();
                                step = Step.DONE;
                                break;
                            }
                            bot.intake.eject();
                            timer.reset();
                            step = Step.RELEASE;
                        }
                        break;

                    case RELEASE:
                        if (timer.seconds() > 0.8) {
                            bot.intake.stop();
                            step = Step.DONE;
                        }
                        break;

                    case DONE:
                        break;
                }
            }
        } finally {
            bot.shutdown();
        }
    }
}
