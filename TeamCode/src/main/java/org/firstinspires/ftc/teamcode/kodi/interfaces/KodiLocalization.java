package org.firstinspires.ftc.teamcode.kodi.interfaces;

import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use KodiPursuit naming.
 */

/**
 * Contract for any localization (Pinpoint, dead wheels). Units are millimetres and degrees. A localization runs its
 * own update thread ({@code startOdometry} / {@code killLocalizationThread}, or {@code updateLocalization} by hand) and
 * publishes a thread-safe snapshot: {@code getLocAsPoint} is the pose, {@code getMotion} adds filtered velocity and the
 * predicted stop point (the default says "not moving"), and {@code getPredictedPose} is just that stop point.
 * {@code isReady} is true once a first valid pose exists, so a path never starts from a stale (0, 0, 0), and
 * {@code isHealthy} turns false when the thread dies or keeps failing, which makes KodiPursuit stop the motors.
 */
public interface KodiLocalization {
    void startOdometry();

    void updateLocalization();

    void killLocalizationThread();

    void printTelemetry(Telemetry telemetry);

    Point getLocAsPoint();

    default MotionState getMotion() {
        return MotionState.still(getLocAsPoint());
    }

    default Point getPredictedPose() {
        return getMotion().predicted;
    }

    default boolean isReady() {
        return true;
    }

    default boolean isHealthy() {
        return true;
    }
}
