package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;

import java.util.List;

/**
 * Fluent Builder for easy library setup. Perfect for beginners.
 */
public class KodiBuilder {

    private final HardwareMap hw;
    private final Telemetry telemetry;

    private KodiMecanumDrive drive;
    private KodiLocalizationHardware loc;

    public KodiBuilder(HardwareMap hw, Telemetry telemetry) {
        this.hw = hw;
        this.telemetry = telemetry;
    }

    /**
     * Configures a standard Mecanum Drivetrain.
     */
    public KodiBuilder withMecanumMotors(String fl, String fr, String bl, String br,
                                         boolean flRev, boolean frRev, boolean blRev, boolean brRev) {
        drive = new KodiMecanumDrive();
        drive.init(hw, fl, fr, bl, br, flRev, frRev, blRev, brRev);
        return this;
    }

    /**
     * Configures localization using goBILDA Pinpoint.
     */
    public KodiBuilder withPinpoint(String name, double xOffMM, double yOffMM,
                                    GoBildaPinpointDriver.EncoderDirection xDir,
                                    GoBildaPinpointDriver.EncoderDirection yDir,
                                    GoBildaPinpointDriver.GoBildaOdometryPods pods) {
        if (loc == null) loc = new KodiLocalizationHardware();
        loc.initPinpoint(hw, name, xOffMM, yOffMM, xDir, yDir, pods);
        return this;
    }

    /**
     * Configures localization using 2 Dead Wheels and the internal IMU.
     */
    public KodiBuilder with2WheelIMU(String vEnc, String hEnc,
                                     RevHubOrientationOnRobot.LogoFacingDirection logo,
                                     RevHubOrientationOnRobot.UsbFacingDirection usb) {
        if (loc == null) loc = new KodiLocalizationHardware();
        loc.init2Wheel(hw, vEnc, hEnc, logo, usb);
        return this;
    }

    /**
     * Enables automatic bulk caching for all Lynx modules (recommended).
     */
    public KodiBuilder enableAutoBulkReads() {
        List<LynxModule> allHubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        return this;
    }

    /**
     * Builds and returns the KodiPursuit instance ready for use.
     */
    public KodiPursuit build() {
        if (drive == null) throw new IllegalStateException("Drivetrain not configured in KodiBuilder");
        if (loc == null) throw new IllegalStateException("Localization not configured in KodiBuilder");

        // Start localization automatically when built
        loc.startOdometry();

        return new KodiPathing(drive, telemetry, loc);
    }
}
