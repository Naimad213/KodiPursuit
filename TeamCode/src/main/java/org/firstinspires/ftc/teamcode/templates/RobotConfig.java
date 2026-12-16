package org.firstinspires.ftc.teamcode.templates;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every value your mechanisms use that you might want to change, in one place so no subsystem has a number or a name
 * buried inside it: the configuration names of your motors and servos ({@code HardwareNames}) and the powers and
 * direction of each mechanism ({@code IntakeConstants}). Add one nested class per mechanism. The drivetrain and the
 * localization are not here, they live in the constants at the top of {@link MyRobot}. A hardware name cannot change
 * while the robot runs, so those stay {@code final}. The powers are {@code public static} and not {@code final} on
 * purpose, with the {@code @Config} mark: FTC Dashboard and KodiVisualizer list them and let you edit them while the
 * OpMode runs (the new power is used the next time {@code collect()} or {@code eject()} is called; {@code REVERSED} is
 * read once when the robot starts). Nothing here moves a robot by itself: the intake only spins when your OpMode calls
 * {@code collect()} or {@code eject()}.
 */
public final class RobotConfig {
    private RobotConfig() {
    }

    public static final class HardwareNames {
        public static final String INTAKE = "intake";
    }

    @Config
    public static final class IntakeConstants {
        public static final boolean REVERSED = false;
        public static double COLLECT_POWER = 1.0;
        public static double EJECT_POWER = -0.8;
    }
}
