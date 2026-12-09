package org.firstinspires.ftc.teamcode.wrapper;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.command.Subsystem;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.hardware.LynxHubManager;
import org.firstinspires.ftc.teamcode.hardware.PowerBudgeter;
import org.firstinspires.ftc.teamcode.hardware.TelemetryCompact;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.util.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.util.KodiBuilder;
import org.firstinspires.ftc.teamcode.util.KodiConfig;
import org.firstinspires.ftc.teamcode.util.KodiConfigException;
import org.firstinspires.ftc.teamcode.util.KodiHardware;
import org.firstinspires.ftc.teamcode.util.KodiIMU;
import org.firstinspires.ftc.teamcode.util.KodiLocalizationHardware;
import org.firstinspires.ftc.teamcode.util.KodiMecanumDrive;
import org.firstinspires.ftc.teamcode.util.MotionState;
import org.firstinspires.ftc.teamcode.util.NullPursuit;
import org.firstinspires.ftc.teamcode.util.Point;
import org.firstinspires.ftc.teamcode.util.PursuitParams;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The one-stop entry point: tell it what hardware you have, then drive. Units are millimetres and degrees. Build it with
 * {@link Builder}: {@code mecanum}, {@code reverseMotors}, then either {@code pinpoint} (offsets in mm,
 * {@code pinpointForwardIsX}) or {@code twoWheel} (hub orientation, {@code encoderDirections}, {@code podOffsets},
 * {@code imuName}); {@code servoPowerInjector} and {@code manageHubs} tune the battery model and hub handling, and
 * {@code strict} makes {@code build} throw one {@link KodiConfigException} instead of returning a safe robot that lists
 * every problem on telemetry. It owns motor write caching and battery compensation, the hub bulk reads (MANUAL, cleared
 * by the odometry thread so your loop does not have to, restored to AUTO by {@code shutdown}), the odometry thread, the
 * {@link Scheduler} of subsystems ({@code update} ticks it) and the 10 Hz {@link TelemetryCompact} ({@code telemetry},
 * {@code flushTelemetry}). {@code add} registers {@link Subsystem}s (lower id runs first), {@code motor(name, tier)} makes a write-cached
 * battery-budgeted motor for one (a wrong name joins {@code getProblems()} without making {@code isOk()} false),
 * {@code initLoop()} prints the init screen at 10 Hz (pose, NOT TUNED, problems) and {@code near(x, y, r)} says whether
 * the robot is about to stop within r mm of a point. {@code follower}, {@code pose}, {@code motion}, {@code predictedPose} and {@code speed} never
 * return null even when setup failed (they fall back to zeros), while {@code drive} and {@code localization} are null
 * then. {@code shutdown} ticks the scheduler once so every subsystem writes its current state (set mechanisms to off first), stops the
 * path, the motors and the odometry thread, and hands hub caching back to the SDK.
 */
public final class KodiRobot {
    private final KodiPursuit follower;
    private final KodiMecanumDrive drive;
    private final KodiLocalizationHardware localization;
    private final LynxHubManager hubManager;
    private final PowerBudgeter budgeter;
    private final Scheduler scheduler = new Scheduler();
    private final Telemetry telemetry;
    private final TelemetryCompact compactTelemetry;
    private final HardwareMap hardwareMap;
    private final List<String> problems;
    private final List<String> subsystemProblems = new ArrayList<>();
    private final PursuitParams tuning = new PursuitParams();

    private KodiRobot(KodiPursuit follower, KodiMecanumDrive drive, KodiLocalizationHardware localization,
                      LynxHubManager hubManager, PowerBudgeter budgeter, Telemetry telemetry,
                      HardwareMap hardwareMap, List<String> problems) {
        this.follower = follower;
        this.drive = drive;
        this.localization = localization;
        this.hubManager = hubManager;
        this.budgeter = budgeter;
        this.telemetry = telemetry;
        this.compactTelemetry = new TelemetryCompact(telemetry);
        this.hardwareMap = hardwareMap;
        this.problems = Collections.unmodifiableList(problems);
    }

    public KodiPursuit follower() {
        return follower;
    }

    public Scheduler scheduler() {
        return scheduler;
    }

    public KodiMecanumDrive drive() {
        return drive;
    }

    public KodiLocalizationHardware localization() {
        return localization;
    }

    public PowerBudgeter budgeter() {
        return budgeter;
    }

    public Point pose() {
        return localization != null ? localization.getLocAsPoint() : new Point(0, 0, 0);
    }

    public MotionState motion() {
        return localization != null ? localization.getMotion() : MotionState.still(new Point(0, 0, 0));
    }

    public Point predictedPose() {
        return motion().predicted;
    }

    public double speed() {
        return motion().speed();
    }

    public double batteryVoltage() {
        return hubManager != null ? hubManager.getLatestBatteryVoltage() : budgeter.getCurrentBatteryVoltage();
    }

    public boolean isOk() {
        return problems.isEmpty();
    }

    public List<String> getProblems() {
        if (subsystemProblems.isEmpty()) return problems;
        List<String> all = new ArrayList<>(problems);
        all.addAll(subsystemProblems);
        return all;
    }

    public HardwareMap hardwareMap() {
        return hardwareMap;
    }

    public List<String> subsystemProblems() {
        return subsystemProblems;
    }

    public void add(Subsystem... subsystems) {
        scheduler.registerSubsystems(subsystems);
    }

    public CachedMotor motor(String configurationName, PowerBudgeter.PriorityTier tier) {
        return motor(configurationName, tier, false);
    }

    public CachedMotor motor(String configurationName, PowerBudgeter.PriorityTier tier, boolean reversed) {
        DcMotorEx raw = KodiHardware.safeGet(hardwareMap, DcMotorEx.class, configurationName, "motor",
                subsystemProblems);
        CachedMotor m = new CachedMotor(raw, tier, budgeter);
        m.configure(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD,
                DcMotor.RunMode.RUN_WITHOUT_ENCODER, DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    public void initLoop() {
        if (!compactTelemetry.beginTick()) return;
        printTelemetry();
        KodiConfig.fill(tuning);
        if (!tuning.missing().isEmpty()) {
            compactTelemetry.addData("NOT TUNED", "set " + tuning.missing() + " above 0 (Dashboard)");
        }
        for (String problem : getProblems()) compactTelemetry.addData("Problem", problem);
        compactTelemetry.commitTick();
    }

    public boolean near(double xMm, double yMm, double radiusMm) {
        Point stop = predictedPose();
        return Math.hypot(stop.x - xMm, stop.y - yMm) < radiusMm;
    }

    public TelemetryCompact telemetry() {
        return compactTelemetry;
    }

    public void update() {
        scheduler.update();
    }

    public boolean flushTelemetry() {
        if (compactTelemetry.beginTick()) return compactTelemetry.commitTick();
        if (telemetry != null) telemetry.clear();
        return false;
    }

    public void printTelemetry() {
        if (!isOk()) {
            follower.printTelemetry();
            return;
        }
        localization.printTelemetry(telemetry);
        follower.printTelemetry();
        telemetry.addData("Battery", "%.2f V%s", batteryVoltage(),
                budgeter.isLoadShedActive() ? " (LOAD SHED)" : "");
    }

    public void shutdown() {
        scheduler.tick(0);
        follower.shutdown();
        if (drive != null) drive.stop();
        if (hubManager != null) restoreAutoBulkReads(hardwareMap);
    }

    private static void restoreAutoBulkReads(HardwareMap hw) {
        KodiHardware.setAllBulkCaching(hw, LynxModule.BulkCachingMode.AUTO, null);
    }

    public static final class Builder {
        private final HardwareMap hw;
        private final Telemetry telemetry;

        private String fl, fr, bl, br;
        private boolean flRev, frRev, blRev, brRev;

        private String pinpointName;
        private double ppX, ppY;
        private GoBildaPinpointDriver.EncoderDirection ppXDir = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        private GoBildaPinpointDriver.EncoderDirection ppYDir = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        private GoBildaPinpointDriver.GoBildaOdometryPods pods = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        private boolean ppForwardIsX = false;

        private String vEnc, hEnc;
        private boolean vEncRev, hEncRev;
        private double forwardPodXMM, strafePodYMM;
        private RevHubOrientationOnRobot.LogoFacingDirection logo;
        private RevHubOrientationOnRobot.UsbFacingDirection usb;
        private String imuName = KodiIMU.DEFAULT_NAME;

        private boolean externalServoInjector = true;
        private boolean hubManagement = true;
        private boolean lenient = true;

        public Builder(HardwareMap hardwareMap, Telemetry telemetry) {
            this.hw = hardwareMap;
            this.telemetry = telemetry;
        }

        public Builder mecanum(String frontLeft, String frontRight, String backLeft, String backRight) {
            this.fl = frontLeft; this.fr = frontRight; this.bl = backLeft; this.br = backRight;
            return this;
        }

        public Builder reverseMotors(boolean frontLeft, boolean frontRight, boolean backLeft, boolean backRight) {
            this.flRev = frontLeft; this.frRev = frontRight; this.blRev = backLeft; this.brRev = backRight;
            return this;
        }

        public Builder pinpoint(String name, double xOffsetMM, double yOffsetMM) {
            this.pinpointName = name;
            this.ppX = xOffsetMM;
            this.ppY = yOffsetMM;
            return this;
        }

        public Builder pinpoint(String name, double xOffsetMM, double yOffsetMM,
                                GoBildaPinpointDriver.GoBildaOdometryPods pods,
                                GoBildaPinpointDriver.EncoderDirection xDir,
                                GoBildaPinpointDriver.EncoderDirection yDir) {
            pinpoint(name, xOffsetMM, yOffsetMM);
            this.pods = pods;
            this.ppXDir = xDir;
            this.ppYDir = yDir;
            return this;
        }

        public Builder pinpointForwardIsX(boolean v) {
            this.ppForwardIsX = v;
            return this;
        }

        public Builder twoWheel(String verticalEncoder, String horizontalEncoder,
                                RevHubOrientationOnRobot.LogoFacingDirection hubLogoFacing,
                                RevHubOrientationOnRobot.UsbFacingDirection hubUsbFacing) {
            this.vEnc = verticalEncoder;
            this.hEnc = horizontalEncoder;
            this.logo = hubLogoFacing;
            this.usb = hubUsbFacing;
            return this;
        }

        public Builder encoderDirections(boolean verticalReversed, boolean horizontalReversed) {
            this.vEncRev = verticalReversed;
            this.hEncRev = horizontalReversed;
            return this;
        }

        public Builder podOffsets(double forwardPodXMM, double strafePodYMM) {
            this.forwardPodXMM = forwardPodXMM;
            this.strafePodYMM = strafePodYMM;
            return this;
        }

        public Builder imuName(String name) {
            this.imuName = name;
            return this;
        }

        public Builder servoPowerInjector(boolean present) {
            this.externalServoInjector = present;
            return this;
        }

        public Builder manageHubs(boolean manage) {
            this.hubManagement = manage;
            return this;
        }

        public Builder strict() {
            this.lenient = false;
            return this;
        }

        public KodiRobot build() {
            List<String> problems = new ArrayList<>();
            PowerBudgeter budgeter = new PowerBudgeter(externalServoInjector);

            LynxHubManager hub = null;
            if (hubManagement && hw != null) {
                try {
                    hub = new LynxHubManager(hw, externalServoInjector);
                    hub.setAlwaysClearExpansionHub(true);
                } catch (RuntimeException e) {
                    problems.add("Could not set up the hub manager: " + e.getMessage());
                }
            }

            KodiBuilder b = new KodiBuilder(hw, telemetry).withBudgeter(budgeter).imuName(imuName);
            if (hub != null) {
                final LynxHubManager h = hub;
                b.withPreUpdate(() -> {
                    h.clearBulkCaches();
                    budgeter.update(h);
                });
            }

            if (fl == null) problems.add("No drivetrain: call .mecanum(frontLeft, frontRight, backLeft, backRight)");
            else b.withMecanumMotors(fl, fr, bl, br, flRev, frRev, blRev, brRev);

            if (pinpointName != null && vEnc != null) {
                problems.add("Both .pinpoint(...) and .twoWheel(...) were given; use only one");
            } else if (pinpointName != null) {
                b.pinpointForwardIsX(ppForwardIsX)
                        .withPinpoint(pinpointName, ppX, ppY, ppXDir, ppYDir, pods);
            } else if (vEnc != null) {
                b.podOffsets(forwardPodXMM, strafePodYMM).with2WheelIMU(vEnc, hEnc, vEncRev, hEncRev, logo, usb);
            } else {
                problems.add("No localization: call .pinpoint(name, xOffsetMM, yOffsetMM) or .twoWheel(...)");
            }

            problems.addAll(b.getErrors());

            if (!problems.isEmpty()) {
                if (hub != null) restoreAutoBulkReads(hw);
                if (!lenient) throw new KodiConfigException(problems);
                return new KodiRobot(new NullPursuit(telemetry, problems), null, null, hub, budgeter,
                        telemetry, hw, problems);
            }

            KodiPursuit follower = b.build();
            return new KodiRobot(follower, b.getDrive(), b.getLocalization(), hub, budgeter, telemetry, hw,
                    new ArrayList<String>());
        }
    }
}
