package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

import java.util.Collections;
import java.util.List;

/**
 * One OpMode that walks you through set-up: motor directions, localization axes, speed tuning, heading tuning, a
 * final square, glide calibration and an automatic self-check. Subclass it and implement {@code setup} to return your
 * {@link KodiRobot.Builder}; override {@code extraTests} to add your own entries. D-pad up/down chooses, A starts a
 * test, BACK returns to the menu. Tune values live in FTC Dashboard under KodiConfig. A wrong hardware name is shown on
 * screen instead of crashing, and telemetry is sent at most 10 times a second.
 */
public abstract class KodiTuner extends LinearOpMode {
    protected abstract KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry);

    protected List<TunerTest> extraTests() {
        return Collections.emptyList();
    }

    @Override
    public void runOpMode() {
        KodiRobot robot = setup(hardwareMap, telemetry).build();
        List<TunerTest> tests = TunerTests.all();
        tests.addAll(extraTests());

        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine(robot.isOk() ? "KodiTuner ready. Press START." : "KodiTuner: FIX THESE FIRST, then re-init");
            robot.printTelemetry();
            robot.flushTelemetry();
            sleep(20);
        }
        if (isStopRequested()) {
            robot.shutdown();
            return;
        }

        try {
            int selected = 0;
            TunerTest active = null;
            boolean prevUp = true, prevDown = true, prevA = true, prevBack = true;

            while (opModeIsActive()) {
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, a = gamepad1.a, back = gamepad1.back;

                if (!robot.isOk()) {
                    robot.printTelemetry();
                } else if (active == null) {
                    telemetry.addLine("== KodiTuner ==   D-pad: choose   A: start");
                    for (int i = 0; i < tests.size(); i++) {
                        telemetry.addLine((i == selected ? "> " : "  ") + tests.get(i).name());
                    }
                    robot.localization().printTelemetry(telemetry);
                    if (up && !prevUp) selected = (selected + tests.size() - 1) % tests.size();
                    if (down && !prevDown) selected = (selected + 1) % tests.size();
                    if (a && !prevA) {
                        active = tests.get(selected);
                        active.start(robot);
                    }
                } else {
                    telemetry.addLine("== " + active.name() + " ==   BACK: menu");
                    telemetry.addLine(active.instructions());
                    boolean done = active.loop(robot, gamepad1, telemetry);
                    if (done || (back && !prevBack)) {
                        active.stop(robot);
                        active = null;
                    }
                }
                prevUp = up; prevDown = down; prevA = a; prevBack = back;
                robot.update();
                robot.flushTelemetry();
                sleep(10);
            }
            if (active != null) active.stop(robot);
        } finally {
            robot.shutdown();
        }
    }
}
