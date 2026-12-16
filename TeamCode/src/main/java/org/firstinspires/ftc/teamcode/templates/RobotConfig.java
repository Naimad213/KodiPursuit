package org.firstinspires.ftc.teamcode.templates;

/**
 * Every value your mechanisms use that you might want to change, in one place so no subsystem has a number or a name
 * buried inside it: the configuration names of your motors and servos ({@code HardwareNames}) and the powers and
 * directions of each mechanism ({@code IntakeConstants}). Add one nested class per mechanism. The drivetrain and the
 * localization are not here, they live in the constants at the top of {@link MyRobot}. Nothing here moves a robot
 * by itself: the intake only spins when your OpMode calls {@code collect()} or {@code eject()}.
 */
public final class RobotConfig {
    private RobotConfig() {
    }

    public static final class HardwareNames {
        public static final String INTAKE = "intake";
    }

    public static final class IntakeConstants {
        public static final boolean REVERSED = false;
        public static final double COLLECT_POWER = 1.0;
        public static final double EJECT_POWER = -0.8;
    }
}
