package org.firstinspires.ftc.teamcode.command;

/**
 * How important a beginner subsystem is to the robot, from {@code CRITICAL} (the mechanism the whole robot depends
 * on, such as a shooter) down to {@code LOW}. A more important subsystem is read, computed and written first every
 * loop and keeps its battery power longest when the voltage sags. Declared once in a subsystem's constructor.
 */
public enum Priority {
    CRITICAL, HIGH, NORMAL, LOW
}
