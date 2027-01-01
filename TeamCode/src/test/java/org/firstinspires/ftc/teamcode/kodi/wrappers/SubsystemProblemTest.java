package org.firstinspires.ftc.teamcode.kodi.wrappers;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiSubsystem;
import org.junit.Test;

/*
 * MOD LOG
 * - 2027-01-01 | bughunt-fixes | test | SubsystemProblemTest: new, subsystem error show in problems.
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
}
