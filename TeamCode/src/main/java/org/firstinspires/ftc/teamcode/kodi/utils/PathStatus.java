package org.firstinspires.ftc.teamcode.kodi.utils;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use kodiPursuit.status() naming.
 */

/**
 * How a path is going or how it ended, as reported by {@code kodiPursuit.status()}: IDLE (nothing started yet), RUNNING,
 * FINISHED (reached the last waypoint), TIMED_OUT (a waypoint took longer than {@code timeoutSec}), LOCALIZATION_LOST
 * (the robot's position became unreadable, so the motors were stopped), KILLED (stopped with {@code kill()} or by an
 * error) and NOT_TUNED (a pursuit value that must be above 0 is still 0, so the robot refused to move).
 */
public enum PathStatus { IDLE, RUNNING, FINISHED, TIMED_OUT, LOCALIZATION_LOST, KILLED, NOT_TUNED }
