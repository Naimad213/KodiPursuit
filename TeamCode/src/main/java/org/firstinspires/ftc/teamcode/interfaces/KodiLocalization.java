package org.firstinspires.ftc.teamcode.interfaces;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Point;

/**
 * Interface for any localization system (Pinpoint, Dead Wheels, etc.)
 */
public interface KodiLocalization {
    /**
     * Starts the background thread for localization updates.
     */
    void startOdometry();

    /**
     * Updates the localization manually (if not using a thread).
     */
    void updateLocalization();

    /**
     * Safely stops the localization background thread.
     */
    void killLocalizationThread();

    /**
     * Displays current position data on the Driver Station.
     */
    void printTelemetry(Telemetry telemetry);

    /**
     * Returns a thread-safe snapshot of the current position.
     */
    Point getLocAsPoint();
}
