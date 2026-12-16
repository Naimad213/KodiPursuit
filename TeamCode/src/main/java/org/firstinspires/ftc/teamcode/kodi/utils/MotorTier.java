package org.firstinspires.ftc.teamcode.kodi.utils;

/**
 * How important a motor is when the battery sags and the robot has to cut power somewhere: CRITICAL motors keep their
 * power longest, DRIVETRAIN motors come next and AUXILIARY motors (an intake, anything the robot can live without for a
 * moment) lose power first. Pass one to {@code robot.motor(...)}; AUXILIARY is the default.
 */
public enum MotorTier { CRITICAL, DRIVETRAIN, AUXILIARY }
