package org.firstinspires.ftc.teamcode.templates.advanced;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.hardware.TelemetryCompact;
import org.firstinspires.ftc.teamcode.templates.MyRobotPinpoint;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

import java.util.ArrayList;
import java.util.List;

/**
 * Level 2: the same autonomous as the beginner template, written with commands, requirements and triggers instead of
 * ifs. It builds the robot with {@code MyRobotPinpoint.describe}, registers {@link AdvancedIntakeSubsystem} (an
 * id-based subsystem with a beam-break and a piece counter) with a default command, registers the two triggers from
 * {@link AdvancedAutoRoutine}, then ticks the scheduler through {@code robot.update()} until the routine is done.
 * Read the README section "Level 2" before copying it.
 */
@Disabled
@Autonomous(name = "Kodi Auto (advanced, commands)", group = "Kodi")
public class AdvancedAutoTemplate extends LinearOpMode {
    @Override
    public void runOpMode() {
        KodiRobot robot = MyRobotPinpoint.describe(hardwareMap, telemetry).build();

        List<String> problems = new ArrayList<>(robot.getProblems());
        AdvancedIntakeSubsystem intake = AdvancedIntakeSubsystem.fromHardware(
                hardwareMap, "intake", "beamBreak", robot.budgeter(), problems);

        Scheduler scheduler = robot.scheduler();
        scheduler.setDefaultCommand(intake, intake.idleCommand());
        scheduler.registerTrigger(AdvancedAutoRoutine.pickupTrigger(robot, intake));
        scheduler.registerTrigger(AdvancedAutoRoutine.scoreTrigger(robot, intake));
        Command drive = AdvancedAutoRoutine.drive(robot, intake);

        TelemetryCompact t = robot.telemetry();
        while (!isStarted() && !isStopRequested()) {
            if (t.beginTick()) {
                robot.printTelemetry();
                for (String p : problems) t.addData("Problem", p);
                t.commitTick();
            }
            sleep(20);
        }

        if (opModeIsActive()) scheduler.schedule(drive);
        while (opModeIsActive() && scheduler.isScheduled(drive)) {
            robot.update();
            if (t.beginTick()) {
                robot.printTelemetry();
                t.addData("Intake", intake.getState());
                t.addInt("Pieces", intake.getPieceCount());
                t.commitTick();
            }
            sleep(5);
        }
        robot.shutdown();
    }
}
