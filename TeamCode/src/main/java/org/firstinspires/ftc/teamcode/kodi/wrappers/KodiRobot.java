package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.builders.DriveConstants;
import org.firstinspires.ftc.teamcode.kodi.builders.KodiBuilder;
import org.firstinspires.ftc.teamcode.kodi.builders.PinpointConstants;
import org.firstinspires.ftc.teamcode.kodi.builders.TwoWheelConstants;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiSubsystem;
import org.firstinspires.ftc.teamcode.kodi.math.PursuitMath;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfigException;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiHardware;
import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.MotorTier;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.firstinspires.ftc.teamcode.kodi.utils.Scheduler;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | driveFieldCentric/stickPower (L229-L239): add null-safe, clamped field-centric manual drive for TeleOp.
 * - 2026-12-29 | pre-release | pre-release | kodiPursuit field/accessor/Javadoc: standardize pursuit naming to kodiPursuit across class.
 * - 2027-01-01 | bughunt-fixes | test | getProblems/printTelemetry: show subsystem errors, one line with count + last.
 * - 2027-01-01 | pre-release | pre-release | schedulerProblem/initLoop/printTelemetry (L147-L278): null-check lastError, dedupe initLoop Problem lines.
 */

/**
 * The one-stop entry point: tell it what hardware you have, then drive. Units are millimetres and degrees. Build it with
 * {@link Builder}: {@code drive(DriveConstants)} and {@code localizer(PinpointConstants or TwoWheelConstants)} (the
 * library works out in the background how to read the position from whichever you pass), or the long form
 * {@code mecanum}, {@code reverseMotors}, {@code pinpoint} / {@code twoWheel}; {@code startPose} (optional: where on the field the robot starts, in millimetres and degrees, for KodiVisualizer),
 * {@code servoPowerInjector} and {@code manageHubs} tune the battery model and hub handling, and {@code strict} makes {@code build} throw one
 * {@link KodiConfigException} instead of returning a safe robot that lists every problem on telemetry.
 * It owns motor write caching and battery compensation, the hub bulk reads (MANUAL, cleared by the odometry timer so your
 * loop does not have to, restored to AUTO by {@code shutdown}), the odometry timer, the subsystem scheduler and the 10 Hz
 * telemetry gate. {@code kodiPursuit()} is the Pure Pursuit path controller; {@code add(...)} registers your {@link KodiSubsystem}s (lower
 * id runs first) and {@code update()} runs them (at most once every 5 ms, so a tight OpMode loop is fine, no sleeping
 * needed); {@code motor(name, reversed, tier)} makes a write-cached, battery-budgeted {@link KodiMotor} for one (a wrong
 * name joins {@code getProblems()} without making {@code isOk()} false); {@code initLoop()} prints the init screen at
 * 10 Hz (pose, NOT TUNED, problems); {@code near(x, y, r)} says whether the robot is about to stop within r mm of a
 * point. {@code driveFieldCentric(x, y, r)} is manual driving in the field frame of the current heading (x = right,
 * y = forward, r = clockwise, each -1 to 1; other finite values are clamped, non-finite ones count as 0); it does
 * nothing while {@code kodiPursuit} is busy, so it never fights a path, after {@code emergencyStop} or {@code shutdown}, or
 * when setup failed. Telemetry goes through the 10 Hz gate: {@code printTelemetry()} plus {@code telemetryDue()}, the {@code add...}
 * calls and {@code sendTelemetry()}, or just {@code flushTelemetry()}. {@code kodiPursuit}, {@code pose}, {@code motion},
 * {@code predictedPose} and {@code speed} never return null even when setup failed (they fall back to zeros).
 * {@code shutdown} ticks the scheduler once so every subsystem writes its current state (set mechanisms to off first),
 * stops the path, zeroes every motor, stops the odometry timer and hands hub caching back to the SDK; it is safe to call
 * twice, and the robot also runs it by itself when the SDK reports that the OpMode ended (Stop button, lost connection,
 * crash). {@code emergencyStop} kills the path and zeroes every motor at once and keeps {@code update} from restarting
 * anything.
 * The OpMode thread claims the shutdown first with an atomic flag (no lock, so it never waits on the SDK thread that
 * runs the OpMode guard), then lets the subsystems write their off state once, then tears everything down; once claimed,
 * the guard's own call and {@code update()} return at once, so nothing zeroes the motors while subsystems still write.
 */
public final class KodiRobot {
    private static final long UPDATE_PERIOD_NS = 5_000_000L;
    private static final Point ZERO_POINT = new Point(0, 0, 0);
    private static final MotionState ZERO_MOTION = MotionState.still(ZERO_POINT);

    private long lastUpdateNs = System.nanoTime() - UPDATE_PERIOD_NS;
    private final List<CachedMotor> madeMotors = new ArrayList<>();
    private final AtomicBoolean shutDown = new AtomicBoolean(false);
    private volatile boolean stopped = false;
    private volatile OpModeGuard guard;
    private final VisualizerBridge visualizer = new VisualizerBridge();
    private final KodiPursuit kodiPursuit;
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

    private KodiRobot(KodiPursuit kodiPursuit, KodiMecanumDrive drive, KodiLocalizationHardware localization,
                      LynxHubManager hubManager, PowerBudgeter budgeter, Telemetry telemetry,
                      HardwareMap hardwareMap, List<String> problems) {
        this.kodiPursuit = kodiPursuit;
        this.drive = drive;
        this.localization = localization;
        this.hubManager = hubManager;
        this.budgeter = budgeter;
        this.telemetry = telemetry;
        this.compactTelemetry = new TelemetryCompact(telemetry);
        this.hardwareMap = hardwareMap;
        this.problems = Collections.unmodifiableList(problems);
    }

    private void attachGuard() {
        this.guard = OpModeGuard.attach(hardwareMap, this::quietShutdown);
    }

    public KodiPursuit kodiPursuit() {
        return kodiPursuit;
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
        return localization != null ? localization.getLocAsPoint() : ZERO_POINT;
    }

    public MotionState motion() {
        return localization != null ? localization.getMotion() : ZERO_MOTION;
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
        String errors = schedulerProblem();
        if (subsystemProblems.isEmpty() && errors == null) return problems;
        List<String> all = new ArrayList<>(problems);
        all.addAll(subsystemProblems);
        if (errors != null) all.add(errors);
        return all;
    }

    private String schedulerProblem() {
        int count = scheduler.getErrorCount();
        if (count == 0) return null;
        Throwable last = scheduler.getLastError();
        String type = last != null ? last.getClass().getSimpleName() : "unknown";
        String msg = last != null ? ": " + last.getMessage() : "";
        return "Subsystem errors: " + count + ", last " + type + msg;
    }

    public HardwareMap hardwareMap() {
        return hardwareMap;
    }

    public List<String> subsystemProblems() {
        return subsystemProblems;
    }

    public void add(KodiSubsystem... subsystems) {
        scheduler.registerSubsystems(subsystems);
    }

    public KodiMotor motor(String configurationName) {
        return motor(configurationName, false, MotorTier.AUXILIARY);
    }

    public KodiMotor motor(String configurationName, boolean reversed) {
        return motor(configurationName, reversed, MotorTier.AUXILIARY);
    }

    public KodiMotor motor(String configurationName, boolean reversed, MotorTier tier) {
        PowerBudgeter.PriorityTier t = tier == MotorTier.CRITICAL ? PowerBudgeter.PriorityTier.CRITICAL_BALLISTICS
                : tier == MotorTier.DRIVETRAIN ? PowerBudgeter.PriorityTier.DRIVETRAIN
                : PowerBudgeter.PriorityTier.AUXILIARY;
        return new KodiMotor(cachedMotor(configurationName, t, reversed));
    }

    CachedMotor cachedMotor(String configurationName, PowerBudgeter.PriorityTier tier, boolean reversed) {
        DcMotorEx raw = KodiHardware.safeGet(hardwareMap, DcMotorEx.class, configurationName, "motor",
                subsystemProblems);
        CachedMotor m = new CachedMotor(raw, tier, budgeter);
        synchronized (madeMotors) {
            madeMotors.add(m);
        }
        m.configure(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD,
                DcMotor.RunMode.RUN_WITHOUT_ENCODER, DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    public void initLoop() {
        if (!compactTelemetry.beginTick()) return;
        printTelemetry(false);
        KodiConfig.fill(tuning);
        if (!tuning.missing().isEmpty()) {
            compactTelemetry.addData("NOT TUNED", "set " + tuning.missing() + " above 0 (KodiVisualizer)");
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

    public boolean update() {
        if (stopped || shutDown.get()) return false;
        long now = System.nanoTime();
        if (now - lastUpdateNs < UPDATE_PERIOD_NS) return false;
        lastUpdateNs = now;
        scheduler.update();
        visualizer.send(pose(), motion(), kodiPursuit.status().name());
        return true;
    }

    public void driveFieldCentric(double x, double y, double r) {
        if (drive == null) return;
        synchronized (drive) {
            if (stopped || shutDown.get() || kodiPursuit.busy()) return;
            drive.driveFieldCentric(stickPower(x), stickPower(y), stickPower(r), pose().theta);
        }
    }

    private static double stickPower(double v) {
        return Math.max(-1.0, Math.min(1.0, PursuitMath.finiteOr(v, 0.0)));
    }

    public boolean telemetryDue() {
        return compactTelemetry.beginTick();
    }

    public boolean sendTelemetry() {
        return compactTelemetry.commitTick();
    }

    public void addInt(String caption, int value) {
        compactTelemetry.addInt(caption, value);
    }

    public void addDouble(String caption, double value, int decimals) {
        compactTelemetry.addDouble(caption, value, decimals);
    }

    public void addBoolean(String caption, boolean value) {
        compactTelemetry.addBoolean(caption, value);
    }

    public void addPose(String caption, double xMm, double yMm, double headingDeg) {
        compactTelemetry.addPose(caption, xMm, yMm, headingDeg);
    }

    public void addData(String caption, Object value) {
        compactTelemetry.addData(caption, value);
    }

    public boolean flushTelemetry() {
        if (compactTelemetry.beginTick()) return compactTelemetry.commitTick();
        if (telemetry != null) telemetry.clear();
        return false;
    }

    public void printTelemetry() {
        printTelemetry(true);
    }

    private void printTelemetry(boolean includeProblems) {
        String errors = includeProblems ? schedulerProblem() : null;
        if (!isOk()) {
            kodiPursuit.printTelemetry();
            if (errors != null && telemetry != null) telemetry.addData("Problem", errors);
            return;
        }
        localization.printTelemetry(telemetry);
        kodiPursuit.printTelemetry();
        telemetry.addData("Battery", "%.2f V%s", batteryVoltage(),
                budgeter.isLoadShedActive() ? " (LOAD SHED)" : "");
        if (includeProblems) {
            for (int i = 0; i < subsystemProblems.size(); i++) {
                telemetry.addData("Problem", subsystemProblems.get(i));
            }
            if (errors != null) telemetry.addData("Problem", errors);
        }
    }

    public void shutdown() {
        if (!shutDown.compareAndSet(false, true)) return;
        if (!stopped) scheduler.tick(0);
        tearDown();
    }

    public void emergencyStop() {
        stopped = true;
        try {
            kodiPursuit.lockout();
        } catch (RuntimeException ignored) {
        }
        try {
            if (drive != null) drive.stop();
        } catch (RuntimeException ignored) {
        }
        zeroMotors();
    }

    public boolean isEmergencyStopped() {
        return stopped;
    }

    private void quietShutdown() {
        if (!shutDown.compareAndSet(false, true)) return;
        tearDown();
    }

    private void tearDown() {
        OpModeGuard g = guard;
        guard = null;
        if (g != null) g.detach();
        try {
            kodiPursuit.shutdown();
        } catch (RuntimeException ignored) {
        }
        try {
            if (drive != null) drive.stop();
        } catch (RuntimeException ignored) {
        }
        zeroMotors();
        if (hubManager != null) {
            try {
                restoreAutoBulkReads(hardwareMap);
            } catch (RuntimeException ignored) {
            }
        }
    }

    private void zeroMotors() {
        synchronized (madeMotors) {
            for (int i = 0; i < madeMotors.size(); i++) {
                CachedMotor m = madeMotors.get(i);
                try {
                    m.setTargetPower(0);
                    m.flush(0.01);
                } catch (RuntimeException ignored) {
                }
            }
        }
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
        private boolean ppForwardIsX = true;

        private String vEnc, hEnc;
        private boolean vEncRev, hEncRev;
        private double forwardPodXMM, strafePodYMM;
        private RevHubOrientationOnRobot.LogoFacingDirection logo;
        private RevHubOrientationOnRobot.UsbFacingDirection usb;
        private String imuName = KodiIMU.DEFAULT_NAME;

        private boolean externalServoInjector = true;
        private boolean hubManagement = true;
        private boolean lenient = true;
        private boolean hasStartPose = false;
        private boolean driveNoted = false;
        private double startX, startY, startHeading;
        private final List<String> setupNotes = new ArrayList<>();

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

        public Builder drive(DriveConstants d) {
            if (d.frontLeftName == null || d.frontRightName == null || d.backLeftName == null || d.backRightName == null) {
                setupNotes.add("DriveConstants is missing a motor name: set frontLeft, frontRight, backLeft and backRight");
                driveNoted = true;
            }
            mecanum(d.frontLeftName, d.frontRightName, d.backLeftName, d.backRightName);
            reverseMotors(d.frontLeftReversed, d.frontRightReversed, d.backLeftReversed, d.backRightReversed);
            return this;
        }

        public Builder localizer(PinpointConstants c) {
            pinpoint(c.name, c.forwardPodXMm, c.strafePodYMm, c.pods, c.forwardDirection, c.strafeDirection);
            pinpointForwardIsX(c.forwardIsX);
            return this;
        }

        public Builder localizer(TwoWheelConstants c) {
            if (c.verticalName == null || c.horizontalName == null) {
                setupNotes.add("TwoWheelConstants is missing an encoder name: set verticalEncoder and horizontalEncoder");
            }
            if (c.logo == null || c.usb == null) {
                setupNotes.add("TwoWheelConstants is missing hubOrientation(logoFacing, usbFacing)");
            }
            twoWheel(c.verticalName, c.horizontalName, c.logo, c.usb);
            encoderDirections(c.verticalReversed, c.horizontalReversed);
            podOffsets(c.forwardPodXMm, c.strafePodYMm);
            if (c.imuName != null) imuName(c.imuName);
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

        public Builder startPose(double xMm, double yMm, double headingDegrees) {
            hasStartPose = true;
            startX = xMm;
            startY = yMm;
            startHeading = headingDegrees;
            return this;
        }

        public Builder strict() {
            this.lenient = false;
            return this;
        }

        public KodiRobot build() {
            List<String> problems = new ArrayList<>(setupNotes);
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

            if (fl == null || fr == null || bl == null || br == null) {
                if (!driveNoted) problems.add("No drivetrain: call .drive(...) or .mecanum(frontLeft, frontRight, backLeft, backRight)");
            } else {
                b.withMecanumMotors(fl, fr, bl, br, flRev, frRev, blRev, brRev);
            }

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
                return withStart(new KodiRobot(new NullPursuit(telemetry, problems), null, null, hub, budgeter,
                        telemetry, hw, problems));
            }

            KodiPursuit kodiPursuit = b.build();
            return withStart(new KodiRobot(kodiPursuit, b.getDrive(), b.getLocalization(), hub, budgeter, telemetry, hw,
                    new ArrayList<String>()));
        }

        private KodiRobot withStart(KodiRobot robot) {
            robot.attachGuard();
            if (hasStartPose) robot.visualizer.startAt(startX, startY, startHeading);
            return robot;
        }
    }
}
