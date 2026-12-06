package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.util.KodiMecanumDrive;

/**
 * Bare-bones motor check. Prefer {@link org.firstinspires.ftc.teamcode.tuning.KodiTuner}, which also
 * checks localization and tunes the follower.
 */
@Disabled
@TeleOp(name = "motorTest", group = "Linear OpMode")
public class motorTest extends LinearOpMode {
    KodiDrive kodiDrive;

    public void initHW(){
        kodiDrive = new KodiMecanumDrive();
        kodiDrive.init(hardwareMap, "frontLeft", "frontRight", "backLeft", "backRight", true, true, true, true);
    }
    @Override
    public void runOpMode() throws InterruptedException {
        initHW();
        waitForStart();
        while(opModeIsActive()){
            kodiDrive.driveRobotCentric(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);

            telemetry.update();
        }
    }
}
