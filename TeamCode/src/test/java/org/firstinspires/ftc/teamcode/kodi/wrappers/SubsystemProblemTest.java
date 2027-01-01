package org.firstinspires.ftc.teamcode.kodi.wrappers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiSubsystem;
import org.junit.Test;

import java.lang.reflect.Constructor;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/*
 * MOD LOG
 * - 2027-01-01 | bughunt-fixes | test | SubsystemProblemTest: new, subsystem error show in problems.
 * - 2027-01-01 | pre-release | pre-release | SubsystemProblemTest: check initLoop prints Problem lines once without duplicates.
 */

/**
 * Checks that an error thrown by a subsystem shows up in the robot's problem list.
 */
public class SubsystemProblemTest {
    @Test
    public void aFailingSubsystemIsListedAsAProblem() {
        KodiRobot robot = new KodiRobot.Builder(null, null).build();
        try {
            robot.add(new KodiSubsystem() {
                @Override public int subsystemId() { return 0; }

                @Override public void compute(double dtSeconds) {
                    throw new IllegalStateException("claw jammed");
                }
            });
            robot.update();
            assertTrue("getProblems() does not mention \"claw jammed\": " + robot.getProblems(),
                    robot.getProblems().stream().anyMatch(p -> p.contains("claw jammed")));
        } finally {
            robot.shutdown();
        }
    }

    @Test
    public void initLoopDoesNotDuplicateProblemLines() {
        List<String> problemValues = new ArrayList<>();
        Telemetry telemetry = (Telemetry) Proxy.newProxyInstance(
                Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class},
                (proxy, method, args) -> {
                    if ("addData".equals(method.getName()) && args != null && args.length >= 2
                            && "Problem".equals(args[0])) {
                        problemValues.add(String.valueOf(args[1]));
                    }
                    if (method.getReturnType() == boolean.class) return false;
                    if (method.getReturnType() == int.class) return 0;
                    return null;
                });
        KodiRobot robot = new KodiRobot.Builder(null, telemetry).build();
        try {
            robot.subsystemProblems().add("missing intake motor");
            robot.add(new KodiSubsystem() {
                @Override public int subsystemId() { return 0; }

                @Override public void compute(double dtSeconds) {
                    throw new IllegalStateException("claw jammed");
                }
            });
            robot.update();
            robot.initLoop();

            long clawMatches = problemValues.stream().filter(p -> p.contains("claw jammed")).count();
            long intakeMatches = problemValues.stream().filter(p -> p.contains("missing intake motor")).count();
            assertEquals("schedulerProblem duplicated in initLoop: " + problemValues, 1, clawMatches);
            assertEquals("subsystemProblem duplicated in initLoop: " + problemValues, 1, intakeMatches);
        } finally {
            robot.shutdown();
        }
    }

    @Test
    public void okRobotInitLoopDoesNotDuplicateProblemLines() throws Exception {
        List<String> problemValues = new ArrayList<>();
        Telemetry telemetry = (Telemetry) Proxy.newProxyInstance(
                Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class},
                (proxy, method, args) -> {
                    if ("addData".equals(method.getName()) && args != null && args.length >= 2
                            && "Problem".equals(args[0])) {
                        problemValues.add(String.valueOf(args[1]));
                    }
                    if (method.getReturnType() == boolean.class) return false;
                    if (method.getReturnType() == int.class) return 0;
                    return null;
                });
        Constructor<KodiRobot> ctor = KodiRobot.class.getDeclaredConstructor(
                KodiPursuit.class, KodiMecanumDrive.class, KodiLocalizationHardware.class,
                LynxHubManager.class, PowerBudgeter.class, Telemetry.class,
                HardwareMap.class, List.class);
        ctor.setAccessible(true);
        KodiRobot robot = ctor.newInstance(
                new NullPursuit(null, Collections.emptyList()),
                new KodiMecanumDrive(),
                new KodiLocalizationHardware(),
                null,
                new PowerBudgeter(),
                telemetry,
                null,
                Collections.emptyList());
        try {
            assertTrue(robot.isOk());
            robot.subsystemProblems().add("missing intake motor");
            robot.add(new KodiSubsystem() {
                @Override public int subsystemId() { return 0; }

                @Override public void compute(double dtSeconds) {
                    throw new IllegalStateException("claw jammed");
                }
            });
            robot.update();
            robot.initLoop();

            long clawMatches = problemValues.stream().filter(p -> p.contains("claw jammed")).count();
            long intakeMatches = problemValues.stream().filter(p -> p.contains("missing intake motor")).count();
            assertEquals("schedulerProblem duplicated in ok initLoop: " + problemValues, 1, clawMatches);
            assertEquals("subsystemProblem duplicated in ok initLoop: " + problemValues, 1, intakeMatches);
        } finally {
            robot.shutdown();
        }
    }
}
