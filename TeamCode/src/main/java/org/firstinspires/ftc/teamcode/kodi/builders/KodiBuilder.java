package org.firstinspires.ftc.teamcode.kodi.builders;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfigException;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiIMU;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiLocalizationHardware;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiMecanumDrive;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiPathing;
import org.firstinspires.ftc.teamcode.kodi.wrappers.NullPursuit;
import org.firstinspires.ftc.teamcode.kodi.wrappers.PowerBudgeter;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

/*
 * MOD LOG
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use KodiPursuit naming.
 */

/**
 * Fluent builder: describe your hardware, call {@link #build()}. Nothing throws while you describe it; every missing
 * device or bad argument is collected and reported together by {@link #build()} (as a {@link KodiConfigException}), or
 * shown on telemetry when {@link #lenient()} is used, in which case it returns a KodiPursuit that does nothing. Units:
 * millimetres and degrees. Order matters in two places: {@code imuName} before {@code with2WheelIMU}, and
 * {@code withBudgeter} before {@code withMecanumMotors}. {@code with2WheelIMU} takes the two encoder names and the hub
 * orientation (optionally encoder directions), {@code podOffsets} gives the pods' position relative to the centre of
 * rotation (forward pod sideways offset, positive right; strafe pod forward offset, positive front),
 * {@code pinpointForwardIsX} converts the Pinpoint's X-forward / Y-left frame, {@code withPreUpdate} sets code the odometry
 * timer runs before every update (for example a hub cache clear), and the odometry timer starts at {@code build()} so
 * the pose is ready by the time you press play.
 */
public class KodiBuilder {
    private final HardwareMap hw;
    private final Telemetry telemetry;
    private final List<String> errors = new ArrayList<>();

    private KodiMecanumDrive drive;
    private KodiLocalizationHardware loc;
    private PowerBudgeter budgeter;
    private Runnable preUpdate;
    private boolean lenient = false;
    private boolean driveConfigured = false;
    private boolean locConfigured = false;
    private String imuName = KodiIMU.DEFAULT_NAME;
    private boolean pinpointForwardIsX = true;
    private double forwardPodXMM = 0, strafePodYMM = 0;

    public KodiBuilder(HardwareMap hw, Telemetry telemetry) {
        this.hw = hw;
        this.telemetry = telemetry;
        if (hw == null) errors.add("HardwareMap is null (pass the OpMode's hardwareMap)");
        if (telemetry == null) errors.add("Telemetry is null (pass the OpMode's telemetry)");
    }

    public KodiBuilder withMecanumMotors(String fl, String fr, String bl, String br,
                                         boolean flRev, boolean frRev, boolean blRev, boolean brRev) {
        if (driveConfigured) {
            errors.add("withMecanumMotors(...) was called twice");
            return this;
        }
        driveConfigured = true;
        if (hw == null) return this;
        drive = new KodiMecanumDrive();
        if (budgeter != null) drive.withBudgeter(budgeter);
        drive.init(hw, fl, fr, bl, br, flRev, frRev, blRev, brRev, errors);
        return this;
    }

    public KodiBuilder withPinpoint(String name, double xOffMM, double yOffMM,
                                    GoBildaPinpointDriver.EncoderDirection xDir,
                                    GoBildaPinpointDriver.EncoderDirection yDir,
                                    GoBildaPinpointDriver.GoBildaOdometryPods pods) {
        if (!claimLocalization("withPinpoint")) return this;
        if (hw == null) return this;
        loc = new KodiLocalizationHardware();
        loc.initPinpoint(hw, name, xOffMM, yOffMM, xDir, yDir, pods, errors);
        return this;
    }

    public KodiBuilder with2WheelIMU(String vEnc, String hEnc,
                                     RevHubOrientationOnRobot.LogoFacingDirection logo,
                                     RevHubOrientationOnRobot.UsbFacingDirection usb) {
        return with2WheelIMU(vEnc, hEnc, false, false, logo, usb);
    }

    public KodiBuilder with2WheelIMU(String vEnc, String hEnc, boolean vReversed, boolean hReversed,
                                     RevHubOrientationOnRobot.LogoFacingDirection logo,
                                     RevHubOrientationOnRobot.UsbFacingDirection usb) {
        if (!claimLocalization("with2WheelIMU")) return this;
        if (hw == null) return this;
        loc = new KodiLocalizationHardware();
        loc.init2Wheel(hw, vEnc, hEnc, vReversed, hReversed, imuName, logo, usb, errors);
        return this;
    }

    public KodiBuilder podOffsets(double forwardPodXMM, double strafePodYMM) {
        if (!Double.isFinite(forwardPodXMM) || !Double.isFinite(strafePodYMM)) {
            errors.add("podOffsets(...) requires finite numbers");
            return this;
        }
        this.forwardPodXMM = forwardPodXMM;
        this.strafePodYMM = strafePodYMM;
        return this;
    }

    public KodiBuilder imuName(String name) {
        if (locConfigured) {
            errors.add("imuName(...) must be called before localization setup; it was ignored");
            return this;
        }
        if (name == null || name.trim().isEmpty()) {
            errors.add("imuName(...) must not be null or blank");
            return this;
        }
        this.imuName = name;
        return this;
    }

    public KodiBuilder pinpointForwardIsX(boolean v) {
        this.pinpointForwardIsX = v;
        return this;
    }

    private boolean claimLocalization(String method) {
        if (locConfigured) {
            errors.add(method + "(...) conflicts with an earlier localization setup; use only one of "
                    + "withPinpoint / with2WheelIMU");
            return false;
        }
        locConfigured = true;
        return true;
    }

    public KodiBuilder withBudgeter(PowerBudgeter budgeter) {
        if (driveConfigured) {
            errors.add("withBudgeter(...) must be called before withMecanumMotors(...); it was ignored");
            return this;
        }
        this.budgeter = budgeter;
        return this;
    }

    public KodiBuilder withPreUpdate(Runnable preUpdate) {
        this.preUpdate = preUpdate;
        return this;
    }

    public KodiBuilder lenient() {
        this.lenient = true;
        return this;
    }

    public List<String> getErrors() {
        return new ArrayList<>(errors);
    }

    public KodiLocalizationHardware getLocalization() {
        return loc;
    }

    public KodiMecanumDrive getDrive() {
        return drive;
    }

    public KodiPursuit build() {
        List<String> all = new ArrayList<>(errors);
        if (!driveConfigured) all.add("No drivetrain configured: call withMecanumMotors(...)");
        if (!locConfigured) all.add("No localization configured: call withPinpoint(...) or with2WheelIMU(...)");

        if (!all.isEmpty()) {
            if (lenient) return new NullPursuit(telemetry, all);
            throw new KodiConfigException(all);
        }

        loc.setPinpointForwardIsX(pinpointForwardIsX);
        loc.setPodOffsets(forwardPodXMM, strafePodYMM);
        if (preUpdate != null) loc.setPreUpdate(preUpdate);
        loc.startOdometry();
        return new KodiPathing(drive, telemetry, loc);
    }
}
