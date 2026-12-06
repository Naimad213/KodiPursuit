package org.firstinspires.ftc.teamcode.templates;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.tuning.KodiTuner;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

/**
 * Tuner template for the robot described in {@link MyRobotTwoWheel}: copy it into your own TeamCode, delete {@code @Disabled},
 * run it, and follow the menu from test 1 downwards. It reuses {@code MyRobotTwoWheel.describe}, so the configuration names,
 * motor reversals and offsets are edited in one place; fill the reversals in after the motor-direction test.
 */
@Disabled
@TeleOp(name = "Kodi Tuner (2-wheel + IMU)", group = "Kodi")
public class TwoWheelTunerTemplate extends KodiTuner {
    @Override
    protected KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry) {
        return MyRobotTwoWheel.describe(hardwareMap, telemetry);
    }
}
