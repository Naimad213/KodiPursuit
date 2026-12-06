package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

/**
 * One entry in the {@link KodiTuner} menu; implement it to add your own checks. {@code start} runs once when the test is
 * chosen, {@code loop} runs every loop while it is active and returns true when the menu should come back, and
 * {@code stop} runs when it ends or BACK is pressed (stop anything that moves there).
 */
public interface TunerTest {
    String name();

    String instructions();

    void start(KodiRobot robot);

    boolean loop(KodiRobot robot, Gamepad gamepad, Telemetry telemetry);

    void stop(KodiRobot robot);
}
