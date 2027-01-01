package org.firstinspires.ftc.teamcode.kodi.tuning;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.interfaces.Subsystem;
import org.firstinspires.ftc.teamcode.kodi.math.KodiPID;
import org.firstinspires.ftc.teamcode.kodi.math.MathUtil;
import org.firstinspires.ftc.teamcode.kodi.math.PursuitMath;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.firstinspires.ftc.teamcode.kodi.utils.Scheduler;
import org.firstinspires.ftc.teamcode.kodi.wrappers.CachedMotor;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.math.BigDecimal;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.DoubleSupplier;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | builtInTests/snap/WheelTest (L134-L225): add ToleranceTest, snap -0.0, motor amps + A-release guard.
 * - 2026-12-28 | 30f90b0 | test | RunTest/SquareTest/ToleranceTest/ToleranceAdvice (L308-L532, L835-L873): add settling, final errors, alternating square, test 10.
 * - 2026-12-28 | 30f90b0 | test | LocalizationCheck/SelfCheck/KalmanTune/PathMetrics (L227-L306, L629-L833): snap pose, plain Kalman Q/R, stop cleanup, final heading err.
 * - 2026-12-28 | uncommitted (verify-fix) | test | WheelTest.ampsText (L186-L188): guard !Double.isFinite so Inf prints n/a.
 * - 2026-12-28 | uncommitted (verify-fix) | test | RunTest.loop (L378-L396): skip Settling on non-FINISHED; hide settled text under 0.05 s.
 * - 2026-12-28 | uncommitted (verify-fix) | test | ToleranceTest.atRest (L515-L518): require abs(omega) < REST_DEG_S (5.0) plus speed < REST_MM_S.
 * - 2026-12-28 | uncommitted (verify-fix) | test | KalmanTune.loop (L745-L749): guard Double.isFinite on kalmanQ/R before BigDecimal.valueOf.
 * - 2026-12-29 | pre-release | pre-release | RunTest/SelfCheck: use r.kodiPursuit() and checkPursuit().
 * - 2027-01-01 | repeatable-tests | test | SquareTest: one A = square, turn 90, turn back 0. home kept from first A, every run same path.
 * - 2027-01-01 | repeatable-tests | test | LineTune: line fixed from first A, drive to farther end, heading 0, turn first if off.
 * - 2027-01-01 | repeatable-tests | test | GlideTune: order fwd+ fwd- side+ side-, so robot come back.
 * - 2027-01-01 | repeatable-tests | test | ToleranceTest: every out hop take new start.
 * - 2027-01-01 | repeatable-tests | test | RunTest/GlideTune: localization lost -> say restart OpMode.
 * - 2027-01-01 | bughunt-fixes | test | LocalizationDiagnosis/class doc: hint say forwardIsX(false) on pinpointConstants.
 * - 2027-01-01 | bughunt-fixes | test | RESTART text: restart only if localization stay lost.
 * - 2027-01-01 | bughunt-fixes | test | ToleranceTest: new start only after return FINISHED, so hop no creep.
 * - 2027-01-01 | bughunt-fixes | test | SquareTest/PathMetrics: judge 90 turn overshoot (waypoint 4 on), say rBr.
 * - 2027-01-01 | pre-release | pre-release | GlideTune (L582-L690): guard COAST health, show RESTART live only when unhealthy.
 */

/**
 * The whole on-robot tuning toolkit in one class: an OpMode that walks you through set-up, with every result shown on
 * the Driver Station telemetry (sent at most 10 times a second). Subclass it and implement {@code setup} to return your
 * {@link KodiRobot.Builder}; override {@code extraTests} to add your own {@link TunerTest}s. D-pad up/down chooses, A
 * starts a test, BACK returns to the menu. Every test can be run again with A, without moving the robot by hand: tests 3,
 * 4 and 6 remember where the first run started (until the test is left) and drive to fixed places at heading 0. Tune values live in KodiVisualizer under KodiConfig. A wrong hardware name is
 * shown on screen instead of crashing. The tests, in tuning order: 1 motor directions, 2 localization check (push the
 * robot by hand), 3 forward speed, 4 strafe speed, 5 heading, 6 square plus heading, 7 glide calibration, 8 self-check
 * (no movement), 9 Kalman velocity (raw against filtered speed live, to set kalmanQ / kalmanR), 10 tolerance check (short
 * hop out and back, then waits for the robot to rest, to set toleranceXY / toleranceR; its start is only taken again after
 * a return that finished). Tests 3 to 6 and 10 drive a path,
 * measure it with {@link PathMetrics} (overshoot, sideways drift, heading overshoot, final error, time; mm, degrees,
 * seconds); tests 3 to 6 print {@link TuningAdvice} (plain-language "raise vBr"-style hints), test 10 prints
 * {@link ToleranceAdvice}, test 1 also shows the current of each drive motor; test 7 prints {@link GlideAdvice} (a hint about
 * glideDecelFwd or glideDecelStrafe once the coast was long enough to judge); test 2 is judged by
 * {@link LocalizationDiagnosis} (forward = +Y, right = +X, counter-clockwise = heading increases; a failing result names
 * the fix, for example {@code .forwardIsX(false)} on pinpointConstants). {@link TunerTest} is one menu entry: {@code start} runs once
 * when chosen, {@code loop} runs every loop and returns true when the menu should come back, {@code stop} runs when it
 * ends or BACK is pressed. The five helper classes are pure logic with no FTC calls, so they are unit tested on a plain
 * JVM. START is the emergency stop in every test: it kills the path, zeroes every motor and ends the OpMode with an
 * exception. The menu-driven tuning style, one OpMode that walks you through tests and tells you what to change,
 * follows Pedro Pathing's tuning OpModes; none of its code is used.
 */
public abstract class KodiTuner extends LinearOpMode {
    protected abstract KodiRobot.Builder setup(HardwareMap hardwareMap, Telemetry telemetry);

    protected List<TunerTest> extraTests() {
        return Collections.emptyList();
    }

    static final class EmergencyStopException extends RuntimeException {
        EmergencyStopException() {
            super("KodiTuner EMERGENCY STOP: START was pressed, the path was killed and every motor was set to 0");
        }
    }

    @Override
    public void runOpMode() {
        KodiRobot robot = setup(hardwareMap, telemetry).build();
        TunerTest active = null;
        try {
            List<TunerTest> tests = builtInTests();
            tests.addAll(extraTests());

            while (opModeInInit()) {
                telemetry.addLine(robot.isOk() ? "KodiTuner ready. Press play. START = emergency stop"
                        : "KodiTuner: FIX THESE FIRST, then re-init");
                robot.printTelemetry();
                robot.flushTelemetry();
            }
            if (isStopRequested()) return;

            int selected = 0;
            boolean prevUp = true, prevDown = true, prevA = true, prevBack = true;

            while (opModeIsActive()) {
                if (gamepad1.start) {
                    robot.emergencyStop();
                    throw new EmergencyStopException();
                }
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, a = gamepad1.a, back = gamepad1.back;

                if (!robot.isOk()) {
                    robot.printTelemetry();
                } else if (active == null) {
                    telemetry.addLine("== KodiTuner ==   D-pad: choose   A: start   START: EMERGENCY STOP");
                    for (int i = 0; i < tests.size(); i++) {
                        telemetry.addLine((i == selected ? "> " : "  ") + tests.get(i).name());
                    }
                    robot.localization().printTelemetry(telemetry);
                    if (up && !prevUp) selected = (selected + tests.size() - 1) % tests.size();
                    if (down && !prevDown) selected = (selected + 1) % tests.size();
                    if (a && !prevA) {
                        active = tests.get(selected);
                        active.start(robot);
                    }
                } else {
                    telemetry.addLine("== " + active.name() + " ==   BACK: menu   START: EMERGENCY STOP");
                    telemetry.addLine(active.instructions());
                    boolean done = active.loop(robot, gamepad1, telemetry);
                    if (done || (back && !prevBack)) {
                        active.stop(robot);
                        active = null;
                    }
                }
                prevUp = up; prevDown = down; prevA = a; prevBack = back;
                robot.update();
                robot.flushTelemetry();
            }
        } finally {
            try {
                if (active != null) active.stop(robot);
            } catch (RuntimeException ignored) {
            }
            robot.shutdown();
        }
    }

    private static List<TunerTest> builtInTests() {
        List<TunerTest> l = new ArrayList<>();
        l.add(new WheelTest());
        l.add(new LocalizationCheck());
        l.add(new LineTune(TuningAdvice.Kind.FORWARD));
        l.add(new LineTune(TuningAdvice.Kind.STRAFE));
        l.add(new HeadingTune());
        l.add(new SquareTest());
        l.add(new GlideTune());
        l.add(new SelfCheck());
        l.add(new KalmanTune());
        l.add(new ToleranceTest());
        return l;
    }

    private static double snap(double v, double half) {
        return Math.abs(v) < half ? 0.0 : v;
    }

    static final class WheelTest extends TunerTest {
        private static final long AMPS_PERIOD_NS = 100_000_000L;

        private final double[] amps = new double[4];
        private long last, ampsAt;
        private boolean ampsRead, aReleased;

        @Override public String name() { return "1. Motor directions"; }

        @Override public String instructions() {
            return "Hold Y = front-left, B = front-right, X = back-left, A = back-right. Each wheel must spin "
                    + "so the ROBOT WOULD MOVE FORWARD (lift the robot!). A wheel going backwards needs "
                    + ".reverseMotors(...). Then use the sticks: left stick = drive/strafe, right stick X = turn right.";
        }

        @Override public void start(KodiRobot r) {
            last = System.nanoTime();
            ampsRead = false;
            aReleased = false;
        }

        private static double readAmps(CachedMotor c) {
            try {
                DcMotorEx raw = c.getRawMotor();
                return raw == null ? Double.NaN : raw.getCurrent(CurrentUnit.AMPS);
            } catch (RuntimeException e) {
                return Double.NaN;
            }
        }

        private static String ampsText(double v) {
            return !Double.isFinite(v) ? "n/a" : String.format("%.2f A", snap(v, 0.005));
        }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            CachedMotor[] m = r.drive().getMotors();
            double dt = (System.nanoTime() - last) * 1e-9;
            last = System.nanoTime();
            if (!g.a) aReleased = true;
            boolean a = g.a && aReleased;
            boolean any = g.y || g.b || g.x || a;
            if (any) {
                m[0].setTargetPower(g.y ? 0.3 : 0);
                m[1].setTargetPower(g.b ? 0.3 : 0);
                m[2].setTargetPower(g.x ? 0.3 : 0);
                m[3].setTargetPower(a ? 0.3 : 0);
                for (CachedMotor c : m) c.flush(dt);
            } else {
                r.drive().driveRobotCentric(g.left_stick_x * 0.5, -g.left_stick_y * 0.5, g.right_stick_x * 0.4);
            }
            t.addData("Power FL / FR", "%.2f / %.2f", snap(m[0].getLastAppliedPower(), 0.005),
                    snap(m[1].getLastAppliedPower(), 0.005));
            t.addData("Power BL / BR", "%.2f / %.2f", snap(m[2].getLastAppliedPower(), 0.005),
                    snap(m[3].getLastAppliedPower(), 0.005));
            if (!ampsRead || last - ampsAt >= AMPS_PERIOD_NS) {
                for (int i = 0; i < amps.length; i++) amps[i] = readAmps(m[i]);
                ampsAt = last;
                ampsRead = true;
            }
            t.addData("Amps FL / FR", "%s / %s", ampsText(amps[0]), ampsText(amps[1]));
            t.addData("Amps BL / BR", "%s / %s", ampsText(amps[2]), ampsText(amps[3]));
            t.addData("Hub writes (sent / skipped)", "%d / %d", m[0].getHardwareWriteCount(), m[0].getDeadbandSkipCount());
            return false;
        }

        @Override public void stop(KodiRobot r) {
            r.drive().stop();
            ampsRead = false;
        }
    }

    static final class LocalizationCheck extends TunerTest {
        private static final String[] ASK = {
                "Hold the robot still, then press A to record the start.",
                "Push the robot FORWARD about 300 mm, then press A.",
                "Put the robot back where it started, then press A.",
                "Slide the robot RIGHT about 300 mm, then press A.",
                "Put the robot back where it started, then press A.",
                "Turn the robot LEFT (counter-clockwise) about 90 degrees, then press A.",
                "All checks done. Press BACK for the menu, or A to start over."
        };

        private int step;
        private Point ref;
        private final List<String> results = new ArrayList<>();
        private boolean prevA;

        @Override public String name() { return "2. Localization check"; }

        @Override public String instructions() {
            return "Push the robot by hand as asked and press A after each move. Expected frame: forward = +Y, "
                    + "right = +X, turning left (counter-clockwise) = heading up. Units: mm and degrees.";
        }

        @Override public void start(KodiRobot r) {
            step = 0;
            results.clear();
            prevA = true;
        }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            Point p = r.pose();
            boolean a = g.a && !prevA;
            prevA = g.a;
            t.addData("Pose", "x %.0f mm  y %.0f mm  heading %.1f deg", snap(p.x, 0.5), snap(p.y, 0.5),
                    snap(p.theta, 0.05));
            t.addData("Pose valid", p.isFinite() && r.localization().isReady() && r.localization().isHealthy());

            t.addLine(ASK[Math.min(step, ASK.length - 1)]);

            if (a) {
                switch (step) {
                    case 0:
                    case 2:
                    case 4:
                        ref = p;
                        step++;
                        break;
                    case 1: {
                        LocalizationDiagnosis.Result res = LocalizationDiagnosis.forward(p.x - ref.x, p.y - ref.y);
                        results.add(res.toString());
                        step++;
                        break;
                    }
                    case 3: {
                        LocalizationDiagnosis.Result res = LocalizationDiagnosis.right(p.x - ref.x, p.y - ref.y);
                        results.add(res.toString());
                        step++;
                        break;
                    }
                    case 5: {
                        LocalizationDiagnosis.Result res = LocalizationDiagnosis.counterClockwise(ref.theta, p.theta);
                        results.add(res.toString());
                        step++;
                        break;
                    }
                    default:
                        start(r);
                        break;
                }
            }
            for (String s : results) t.addLine(s);
            return false;
        }

        @Override public void stop(KodiRobot r) {
            r.drive().stop();
            step = 0;
            results.clear();
        }
    }

    private static final String RESTART = "Localization is lost. If it does not come back: press BACK, press STOP, "
            + "then restart the OpMode.";

    abstract static class RunTest extends TunerTest {
        protected final PursuitParams params = new PursuitParams();
        private PathMetrics metrics;
        private boolean running, prevA;
        private double t0, finishSec, settleSec;
        private double[] target;
        private PathStatus outcome;
        private List<String> advice = new ArrayList<>();
        private int run;

        protected abstract double[] queue(KodiPursuit f, Point start, int run);

        protected abstract TuningAdvice.Kind kind();

        protected PathMetrics measure(Point start, double[] target) {
            return new PathMetrics(start, target[0], target[1], target[2]);
        }

        protected void forget() { }

        protected void sample(PathMetrics m, Point pose, int waypoint) { }

        protected boolean atRest(KodiRobot r, double sinceFinishSec) { return true; }

        protected void showRunning(Telemetry t, double sec) { }

        protected List<String> advise(PathStatus status, PathMetrics m, double[] target, double settleSec,
                                      double totalSec) {
            return TuningAdvice.advise(kind(), status, m, params);
        }

        private void reset() {
            running = false;
            outcome = null;
            advice.clear();
            run = 0;
            forget();
        }

        @Override public void start(KodiRobot r) { reset(); prevA = true; }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            boolean a = g.a && !prevA;
            prevA = g.a;
            Point p = r.pose();
            KodiPursuit f = r.kodiPursuit();

            if (!running) {
                t.addLine("Clear space around the robot, then press A to run. Edit KodiConfig in KodiVisualizer "
                        + "between runs.");
                KodiConfig.fill(params);
                String missing = params.missing();
                if (!missing.isEmpty()) {
                    t.addLine("NOT TUNED: " + missing + " are 0. Set them above 0 in KodiVisualizer (KodiConfig); "
                            + "try 0.2 for the max powers, and a small distance such as 300 for targetR.");
                } else if (a && p.isFinite()) {
                    target = queue(f, p, run);
                    metrics = measure(p, target);
                    f.execute();
                    t0 = KodiPID.systemSeconds();
                    running = true;
                    outcome = null;
                    advice.clear();
                }
            } else {
                double sec = KodiPID.systemSeconds() - t0;
                metrics.record(p, sec);
                sample(metrics, p, f.waypointIndex());
                if (outcome == null) {
                    t.addData("Running", "wp %d  %.1f s", f.waypointIndex(), sec);
                    showRunning(t, sec);
                    if (f.finished()) {
                        outcome = f.status();
                        finishSec = sec;
                    }
                } else {
                    t.addData("Settling", "%.1f s", sec - finishSec);
                }
                if (outcome != null && (outcome != PathStatus.FINISHED || atRest(r, sec - finishSec))) {
                    running = false;
                    settleSec = sec - finishSec;
                    KodiConfig.fill(params);
                    advice = advise(outcome, metrics, target, settleSec, sec);
                    run++;
                }
            }
            if (!advice.isEmpty()) {
                t.addData("Last run", "%s  overshoot %.0f mm  drift %.0f mm  turn overshoot %.1f deg  %.1f s",
                        outcome, metrics.getMaxOvershootMm(), metrics.getMaxCrossTrackMm(),
                        metrics.getMaxHeadingOvershootDeg(), metrics.getDurationSec());
                String end = String.format("xy %.0f mm (tol %.0f)",
                        metrics.getFinalErrorMm(target[0], target[1]), params.toleranceXY);
                double heading = metrics.getFinalHeadingErrorDeg(target[2]);
                if (!Double.isNaN(heading)) {
                    end += String.format("  heading %.1f deg (tol %.1f)", heading, params.toleranceR);
                }
                if (settleSec >= 0.05) end += String.format("  settled in %.1f s", settleSec);
                t.addData("Final error", end);
                for (String s : advice) t.addLine("-> " + s);
                if (outcome == PathStatus.LOCALIZATION_LOST && !r.localization().isHealthy()) t.addLine(RESTART);
            }
            return false;
        }

        @Override public void stop(KodiRobot r) {
            r.kodiPursuit().kill();
            reset();
        }
    }

    static final class LineTune extends RunTest {
        private static final double LENGTH_MM = 1000, HEADING_OFF_DEG = 5;

        private final TuningAdvice.Kind kind;
        private Point origin;

        LineTune(TuningAdvice.Kind kind) { this.kind = kind; }

        @Override public String name() {
            return kind == TuningAdvice.Kind.FORWARD ? "3. Tune forward speed (vV vA vBr)"
                    : "4. Tune strafe speed (hV hA hBr)";
        }

        @Override public String instructions() {
            return "The first A fixes a 1000 mm line from here, " + (kind == TuningAdvice.Kind.FORWARD
                    ? "along field +Y (forward at heading 0)" : "along field +X (right at heading 0)")
                    + ". Each A drives to the end farther from the robot, at heading 0. Tune "
                    + (kind == TuningAdvice.Kind.FORWARD ? "vV/vA/vBr" : "hV/hA/hBr")
                    + " in KodiVisualizer. Start with a low max speed, raise it until it overshoots, then raise the brake distance.";
        }

        @Override protected TuningAdvice.Kind kind() { return kind; }

        @Override protected void forget() { origin = null; }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            if (origin == null) origin = s;
            double farX = origin.x + (kind == TuningAdvice.Kind.STRAFE ? LENGTH_MM : 0);
            double farY = origin.y + (kind == TuningAdvice.Kind.FORWARD ? LENGTH_MM : 0);
            boolean out = Math.hypot(farX - s.x, farY - s.y) >= Math.hypot(origin.x - s.x, origin.y - s.y);
            double tx = out ? farX : origin.x;
            double ty = out ? farY : origin.y;
            if (Math.abs(MathUtil.angleDiffDeg(0, s.theta)) > HEADING_OFF_DEG) f.goTo(s.x, s.y, 0);
            f.goTo(tx, ty, 0);
            return new double[]{tx, ty, 0};
        }
    }

    static final class HeadingTune extends RunTest {
        @Override public String name() { return "5. Tune heading (rV rA rBr)"; }

        @Override public String instructions() {
            return "Turns 90 degrees left, then right, in place. Tune rV/rA/rBr in KodiVisualizer.";
        }

        @Override protected TuningAdvice.Kind kind() { return TuningAdvice.Kind.HEADING; }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            double th = MathUtil.normalizeDeg360(s.theta + (run % 2 == 0 ? 90 : -90));
            f.goTo(s.x, s.y, th);
            return new double[]{s.x, s.y, th};
        }
    }

    static final class SquareTest extends RunTest {
        private static final double SIDE_MM = 600, TURN_DEG = 90;
        private static final int TURN_WAYPOINT = 4;

        private Point home;

        @Override public String name() { return "6. Square + heading (targetR targetT)"; }

        @Override public String instructions() {
            return "The first A saves the start. Each A goes there at heading 0, drives a 600 mm square, turns to 90 degrees "
                    + "and turns back to 0. Corners cut too wide: lower targetR. Wobble on the legs: raise targetR or lower "
                    + "targetT. The turn overshoot is that of the 90 degree turn.";
        }

        @Override protected TuningAdvice.Kind kind() { return TuningAdvice.Kind.PATH; }

        @Override protected void forget() { home = null; }

        @Override protected void sample(PathMetrics m, Point pose, int waypoint) {
            if (waypoint >= TURN_WAYPOINT) m.recordTurnOvershoot(pose, TURN_DEG);
        }

        @Override protected List<String> advise(PathStatus status, PathMetrics m, double[] target, double settleSec,
                                                double totalSec) {
            List<String> out = super.advise(status, m, target, settleSec, totalSec);
            if (status == PathStatus.FINISHED && m.getMaxHeadingOvershootDeg() > Math.max(2 * params.toleranceR, 5)) {
                out.add(String.format("Overshot the 90 degree turn by %.1f deg: raise rBr or lower rV.",
                        m.getMaxHeadingOvershootDeg()));
            }
            return out;
        }

        @Override protected PathMetrics measure(Point start, double[] target) {
            return new PathMetrics(new Point(target[0], target[1], target[2]), target[0], target[1], target[2]);
        }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            if (home == null) home = s;
            double x = home.x, y = home.y;
            f.goTo(x, y, 0)
                    .goTo(x, y + SIDE_MM)
                    .goTo(x + SIDE_MM, y + SIDE_MM)
                    .goTo(x + SIDE_MM, y)
                    .goTo(x, y, TURN_DEG)
                    .goTo(x, y, 0);
            return new double[]{x, y, 0};
        }
    }

    static final class ToleranceTest extends RunTest {
        private static final double HOP_MM = 400, TURN_DEG = 45, REST_MM_S = 30.0, REST_DEG_S = 5.0,
                MAX_SETTLE_SEC = 3.0, HINT_SEC = 2.5;

        private double originX, originY, originHeading;
        private PathStatus lastEnded;

        @Override public String name() { return "10. Tolerance check (toleranceXY toleranceR)"; }

        @Override public String instructions() {
            return "A hops 400 mm along field +Y and turns 45 degrees, the next A returns. The start is taken on the first A "
                    + "and again after a return that finished; a failed return keeps it. After the path ends the robot is measured once it has come to rest.";
        }

        @Override protected TuningAdvice.Kind kind() { return TuningAdvice.Kind.PATH; }

        @Override protected void forget() { lastEnded = null; }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            boolean out = run % 2 == 0;
            if (run == 0 || (out && lastEnded == PathStatus.FINISHED)) {
                originX = s.x;
                originY = s.y;
                originHeading = s.theta;
            }
            double y = out ? originY + HOP_MM : originY;
            double th = out ? MathUtil.normalizeDeg360(originHeading + TURN_DEG) : originHeading;
            f.goTo(originX, y, th);
            return new double[]{originX, y, th};
        }

        @Override protected boolean atRest(KodiRobot r, double sinceFinishSec) {
            MotionState m = r.motion();
            return (m.speed() < REST_MM_S && Math.abs(m.omega) < REST_DEG_S) || sinceFinishSec >= MAX_SETTLE_SEC;
        }

        @Override protected void showRunning(Telemetry t, double sec) {
            if (sec > HINT_SEC) {
                t.addLine("slow: raise toleranceXY/toleranceR or check max power and vBr/rBr");
            }
        }

        @Override protected List<String> advise(PathStatus status, PathMetrics m, double[] target, double settleSec,
                                                double totalSec) {
            lastEnded = status;
            return ToleranceAdvice.advise(status, m.getFinalErrorMm(target[0], target[1]),
                    m.getFinalHeadingErrorDeg(target[2]), settleSec, totalSec, params.toleranceXY, params.toleranceR);
        }
    }

    static final class GlideTune extends TunerTest {
        private static final double POWER = 0.5, DRIVE_SEC = 0.6, MAX_COAST_SEC = 3.0, STOPPED_MM_S = 30.0;

        private enum Phase { WAIT, DRIVE, COAST }

        private final DoubleSupplier clock;
        private final PursuitParams params = new PursuitParams();
        private final double[] rb = new double[2];
        private List<String> advice = new ArrayList<>();
        private Phase phase = Phase.WAIT;
        private boolean prevA, lostLocalization;
        private int run;
        private double t0, cutSpeed, predictedAlong, cutX, cutY, cutHeading;

        GlideTune() { this(KodiPID::systemSeconds); }

        GlideTune(DoubleSupplier clock) { this.clock = clock; }

        static boolean strafe(int run) { return run / 2 % 2 == 1; }

        static double sign(int run) { return run % 2 == 0 ? 1 : -1; }

        @Override public String name() { return "7. Glide calibration"; }

        @Override public String instructions() {
            return "Needs about 1.5 m of free space. A = drive for 0.6 s at half power, cut the power and measure "
                    + "how far it coasts. Runs go forward, backward, right, left, so the robot comes back. The hint tells you what to "
                    + "set glideDecelFwd / glideDecelStrafe to in KodiVisualizer.";
        }

        @Override public void start(KodiRobot r) {
            phase = Phase.WAIT;
            prevA = true;
            lostLocalization = false;
            run = 0;
            advice.clear();
            r.drive().stop();
        }

        private void onLocalizationLost(KodiRobot r) {
            r.drive().stop();
            advice = new ArrayList<>();
            advice.add("Localization fault: " + r.localization().getLastProblem());
            lostLocalization = true;
            phase = Phase.WAIT;
        }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            boolean a = g.a && !prevA;
            prevA = g.a;
            MotionState m = r.motion();
            double now = clock.getAsDouble();
            int axis = strafe(run) ? 0 : 1;

            switch (phase) {
                case WAIT:
                    t.addLine("Next run: " + (strafe(run) ? "sideways " : "forward ") + (sign(run) > 0 ? "(+)" : "(-)")
                            + ". Clear the space, then press A.");
                    if (a) {
                        advice.clear();
                        lostLocalization = false;
                        phase = Phase.DRIVE;
                        t0 = now;
                    }
                    break;

                case DRIVE:
                    if (!r.localization().isHealthy()) {
                        onLocalizationLost(r);
                        break;
                    }
                    r.drive().driveRobotCentric(strafe(run) ? sign(run) * POWER : 0, strafe(run) ? 0 : sign(run) * POWER, 0);
                    t.addData("Driving", "raw %.0f  filtered %.0f mm/s", Math.hypot(m.vx, m.vy), Math.hypot(m.fvx, m.fvy));
                    if (now - t0 >= DRIVE_SEC) {
                        PursuitMath.fieldToRobot(m.fvx, m.fvy, m.pose.theta, rb);
                        cutSpeed = Math.abs(rb[axis]);
                        PursuitMath.fieldToRobot(m.predicted.x - m.pose.x, m.predicted.y - m.pose.y, m.pose.theta, rb);
                        predictedAlong = Math.abs(rb[axis]);
                        cutX = m.pose.x;
                        cutY = m.pose.y;
                        cutHeading = m.pose.theta;
                        r.drive().stop();
                        phase = Phase.COAST;
                        t0 = now;
                    }
                    break;

                case COAST:
                    if (!r.localization().isHealthy()) {
                        onLocalizationLost(r);
                        break;
                    }
                    r.drive().stop();
                    t.addData("Coasting", "raw %.0f  filtered %.0f mm/s", Math.hypot(m.vx, m.vy), Math.hypot(m.fvx, m.fvy));
                    if ((m.speed() < STOPPED_MM_S && now - t0 > 0.2) || now - t0 > MAX_COAST_SEC) {
                        PursuitMath.fieldToRobot(m.pose.x - cutX, m.pose.y - cutY, cutHeading, rb);
                        KodiConfig.fill(params);
                        advice = GlideAdvice.advise(strafe(run) ? "glideDecelStrafe" : "glideDecelFwd", cutSpeed,
                                Math.abs(rb[axis]), predictedAlong,
                                strafe(run) ? params.glideDecelStrafe : params.glideDecelFwd);
                        run++;
                        phase = Phase.WAIT;
                    }
                    break;
            }
            for (String s : advice) t.addLine("-> " + s);
            if (lostLocalization && !r.localization().isHealthy()) t.addLine(RESTART);
            return false;
        }

        @Override public void stop(KodiRobot r) {
            r.drive().stop();
            lostLocalization = false;
            phase = Phase.WAIT;
        }
    }

    static final class SelfCheck extends TunerTest {
        private final List<String> lines = new ArrayList<>();
        private final ElapsedTime wait = new ElapsedTime();
        private boolean prevA;
        private int phase;
        private long updatesAtStart;

        @Override public String name() { return "8. Self-check (no movement)"; }

        @Override public String instructions() { return "Runs automatic checks. The robot must be still. A = run again."; }

        @Override public void start(KodiRobot r) { prevA = true; runChecks(r); }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            if (g.a && !prevA && phase == 0) runChecks(r);
            prevA = g.a;
            if (phase == 1 && wait.milliseconds() >= 250) checkTimers(r);
            else if (phase == 2 && wait.milliseconds() >= 150) checkPursuit(r);
            for (String s : lines) t.addLine(s);
            if (phase != 0) t.addLine("... checking");
            return false;
        }

        private void add(boolean ok, String what, String detail) {
            lines.add((ok ? "PASS  " : "FAIL  ") + what + (detail.isEmpty() ? "" : " - " + detail));
        }

        private void runChecks(KodiRobot r) {
            lines.clear();
            add(r.isOk(), "Setup", r.isOk() ? "" : r.getProblems().toString());

            double v = r.batteryVoltage();
            add(v > 11.0 && v < 15.0, "Battery", String.format("%.2f V%s", v, v <= 11.0 ? " (charge it!)" : ""));

            Point p = r.pose();
            add(p.isFinite(), "Pose is a real number", String.format("x %.0f mm  y %.0f mm  heading %.1f deg",
                    snap(p.x, 0.5), snap(p.y, 0.5), snap(p.theta, 0.05)));
            add(r.localization().isReady() && r.localization().isHealthy(), "Localization ready and healthy",
                    r.localization().getLastProblem());

            MotionState ms = r.motion();
            add(ms.speed() < 50, "Speed is about 0 at rest", String.format("%.0f mm/s", ms.speed()));
            add(ms.glideDistance() < 5, "Predicted stop equals the pose at rest", String.format("%.1f mm apart", ms.glideDistance()));

            updatesAtStart = r.localization().getUpdateCount();
            wait.reset();
            phase = 1;
        }

        private void checkTimers(KodiRobot r) {
            long updates = r.localization().getUpdateCount() - updatesAtStart;
            add(updates >= 5, "Odometry task running", updates + " updates in 250 ms (expect about 25)");

            CachedMotor m = r.drive().getMotors()[0];
            r.drive().stop();
            long before = m.getHardwareWriteCount();
            for (int i = 0; i < 50; i++) r.drive().stop();
            add(m.getHardwareWriteCount() - before == 0, "Motor write caching",
                    "50 identical stop commands -> " + (m.getHardwareWriteCount() - before) + " hub writes");

            r.kodiPursuit().goTo(Double.NaN, 0).goTo(0, Double.POSITIVE_INFINITY);
            r.kodiPursuit().execute();
            wait.reset();
            phase = 2;
        }

        private void checkPursuit(KodiRobot r) {
            KodiPursuit f = r.kodiPursuit();
            add(f.finished(), "KodiPursuit ignores NaN waypoints and finishes", f.status().toString());

            Scheduler s = new Scheduler();
            StringBuilder order = new StringBuilder();
            s.registerSubsystems(probe(1, order), probe(0, order));
            s.tick(0.01);
            add(order.toString().equals("00 11 "), "Subsystem order (id 0 first)", order.toString());
            phase = 0;
        }

        private static Subsystem probe(int id, StringBuilder log) {
            return new Subsystem() {
                @Override public int subsystemId() { return id; }
                @Override public void readSensors(double dt) { log.append(id); }
                @Override public void compute(double dt) { log.append(id).append(' '); }
            };
        }

        @Override public void stop(KodiRobot r) {
            phase = 0;
            lines.clear();
            r.kodiPursuit().kill();
            r.drive().stop();
        }
    }

    static final class KalmanTune extends TunerTest {
        private double maxRaw, maxFiltered;
        private boolean prevA;

        @Override public String name() { return "9. Kalman velocity (kalmanQ kalmanR)"; }

        @Override public String instructions() {
            return "Push the robot by hand or drive it. Raw speed is the sensor, filtered speed is what the predicted stop "
                    + "uses. Both kalmanQ and kalmanR must be above 0 for the filter to act. Start with Q 0.1 and R 1: raise Q "
                    + "if the filtered speed lags, raise R if it is still jumpy. A = reset the peaks.";
        }

        @Override public void start(KodiRobot r) { maxRaw = 0; maxFiltered = 0; prevA = true; }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            if (g.a && !prevA) { maxRaw = 0; maxFiltered = 0; }
            prevA = g.a;
            MotionState m = r.motion();
            double raw = Math.hypot(m.vx, m.vy);
            double filtered = Math.hypot(m.fvx, m.fvy);
            maxRaw = Math.max(maxRaw, raw);
            maxFiltered = Math.max(maxFiltered, filtered);
            boolean filterOn = Double.isFinite(KodiConfig.kalmanQ) && Double.isFinite(KodiConfig.kalmanR)
                    && KodiConfig.kalmanQ > 0 && KodiConfig.kalmanR > 0;
            t.addData("Filter", filterOn
                    ? "ON  Q " + BigDecimal.valueOf(KodiConfig.kalmanQ).toPlainString() + "  R "
                    + BigDecimal.valueOf(KodiConfig.kalmanR).toPlainString() : "OFF (set kalmanQ and kalmanR above 0)");
            t.addData("Raw speed", "%.0f mm/s   peak %.0f", raw, maxRaw);
            t.addData("Filtered speed", "%.0f mm/s   peak %.0f", filtered, maxFiltered);
            t.addData("Predicted stop", "%.0f mm ahead", m.glideDistance());
            return false;
        }

        @Override public void stop(KodiRobot r) {
            r.drive().stop();
            maxRaw = 0;
            maxFiltered = 0;
        }
    }

    public abstract static class TunerTest {
        public abstract String name();

        public abstract String instructions();

        public abstract void start(KodiRobot robot);

        public abstract boolean loop(KodiRobot robot, Gamepad gamepad, Telemetry telemetry);

        public abstract void stop(KodiRobot robot);
    }

    static final class PathMetrics {
        private final double sx, sy, startTheta;
        private final double length, ux, uy;
        private final double turn;

        private double maxOvershoot, maxCross, maxHeadingOvershoot;
        private double lastX, lastY, lastTheta;
        private double firstTime = Double.NaN, lastTime;

        public PathMetrics(Point start, double targetX, double targetY, double targetTheta) {
            sx = start.x;
            sy = start.y;
            startTheta = start.theta;
            double dx = targetX - sx, dy = targetY - sy;
            length = Math.hypot(dx, dy);
            ux = length > 1e-9 ? dx / length : 0;
            uy = length > 1e-9 ? dy / length : 0;
            turn = Double.isNaN(targetTheta) ? 0 : MathUtil.angleDiffDeg(targetTheta, startTheta);
            lastX = sx;
            lastY = sy;
            lastTheta = startTheta;
        }

        public void record(Point pose, double timeSec) {
            if (pose == null || !pose.isFinite() || !Double.isFinite(timeSec)) return;
            if (Double.isNaN(firstTime)) firstTime = timeSec;
            lastTime = timeSec;
            lastX = pose.x;
            lastY = pose.y;
            lastTheta = pose.theta;
            if (length > 1e-9) {
                double rx = pose.x - sx, ry = pose.y - sy;
                double along = rx * ux + ry * uy;
                double cross = Math.abs(rx * uy - ry * ux);
                maxOvershoot = Math.max(maxOvershoot, along - length);
                maxCross = Math.max(maxCross, cross);
            }
            if (Math.abs(turn) > 1e-9) {
                double progress = MathUtil.angleDiffDeg(pose.theta, startTheta);
                maxHeadingOvershoot = Math.max(maxHeadingOvershoot, Math.signum(turn) * progress - Math.abs(turn));
            }
        }


        public void recordTurnOvershoot(Point pose, double turnDeg) {
            if (pose == null || !pose.isFinite()) return;
            double progress = MathUtil.angleDiffDeg(pose.theta, startTheta);
            maxHeadingOvershoot = Math.max(maxHeadingOvershoot, Math.signum(turnDeg) * progress - Math.abs(turnDeg));
        }

        public double getLengthMm() { return length; }
        public double getTurnDeg() { return turn; }
        public double getMaxOvershootMm() { return Math.max(0, maxOvershoot); }
        public double getMaxCrossTrackMm() { return maxCross; }
        public double getMaxHeadingOvershootDeg() { return Math.max(0, maxHeadingOvershoot); }
        public double getDurationSec() { return Double.isNaN(firstTime) ? 0 : lastTime - firstTime; }

        public double getFinalErrorMm(double targetX, double targetY) {
            return Math.hypot(targetX - lastX, targetY - lastY);
        }

        public double getFinalHeadingErrorDeg(double targetTheta) {
            return Double.isNaN(targetTheta) ? Double.NaN : Math.abs(MathUtil.angleDiffDeg(targetTheta, lastTheta));
        }
    }

    static final class ToleranceAdvice {
        private ToleranceAdvice() {
        }

        public static final double SLOW_SETTLE_SEC = 1.0;
        public static final double SLOW_TOTAL_SEC = 4.0;

        public static List<String> advise(PathStatus status, double xyErrorMm, double headingErrorDeg,
                                          double settleSec, double totalSec, double toleranceXY, double toleranceR) {
            List<String> out = new ArrayList<>();
            if (status == PathStatus.TIMED_OUT) {
                out.add("TIMED OUT: raise toleranceXY/toleranceR, or check max power and vBr/rBr.");
                return out;
            }
            if (status != PathStatus.FINISHED) {
                out.add("Run did not finish (" + status + "): no tolerance advice.");
                return out;
            }
            if (xyErrorMm > toleranceXY) {
                out.add(String.format("Coasted to %.0f mm off (toleranceXY %.0f): raise vBr or lower vV.",
                        xyErrorMm, toleranceXY));
            }
            if (headingErrorDeg > toleranceR) {
                out.add(String.format("Coasted to %.1f deg off (toleranceR %.1f): raise rBr or lower rV.",
                        headingErrorDeg, toleranceR));
            }
            if (settleSec > SLOW_SETTLE_SEC || totalSec > SLOW_TOTAL_SEC) {
                out.add(String.format("Slow (%.1f s, %.1f s of it settling): raise toleranceXY/toleranceR.",
                        totalSec, settleSec));
            }
            if (out.isEmpty()) {
                boolean wellInside = xyErrorMm <= 0.5 * toleranceXY
                        && (Double.isNaN(headingErrorDeg) || headingErrorDeg <= 0.5 * toleranceR);
                out.add(wellInside ? "Well inside tolerance: values are good, or tighten them."
                        : "Inside tolerance: values are good.");
            }
            return out;
        }
    }


    static final class TuningAdvice {
        private TuningAdvice() {
        }

        public enum Kind {
            FORWARD,
            STRAFE,
            HEADING,
            PATH
        }

        public static List<String> advise(Kind kind, PathStatus status, PathMetrics m, PursuitParams p) {
            List<String> out = new ArrayList<>();

            if (status == PathStatus.TIMED_OUT) {
                out.add("TIMED OUT: the robot never arrived. Check motor directions (test 1) and that the pose axes "
                        + "match (test 2); otherwise the tolerance is too tight or the max speed too low.");
                return out;
            }
            if (status == PathStatus.LOCALIZATION_LOST) {
                out.add("LOCALIZATION LOST: check the Pinpoint / odometry wiring and run the localization check (test 2).");
                return out;
            }
            if (status == PathStatus.KILLED) {
                out.add("Stopped by you.");
                return out;
            }
            if (status == PathStatus.NOT_TUNED) {
                out.add("NOT TUNED: set all required pursuit parameters above 0 first.");
                return out;
            }

            switch (kind) {
                case FORWARD:
                case STRAFE: {
                    String v = kind == Kind.FORWARD ? "vV" : "hV";
                    String br = kind == Kind.FORWARD ? "vBr" : "hBr";
                    String a = kind == Kind.FORWARD ? "vA" : "hA";
                    if (m.getMaxOvershootMm() > Math.max(1.5 * p.toleranceXY, 0.03 * m.getLengthMm())) {
                        out.add(String.format("Overshot by %.0f mm: raise %s (brake earlier) or lower %s.",
                                m.getMaxOvershootMm(), br, v));
                    }
                    if (m.getMaxCrossTrackMm() > Math.max(2 * p.toleranceXY, 0.08 * m.getLengthMm())) {
                        out.add(String.format("Drifted %.0f mm sideways: raise targetT, or check the strafe/forward "
                                + "wheel balance and the pose axes (test 2).", m.getMaxCrossTrackMm()));
                    }
                    if (m.getDurationSec() > 4.0 + m.getLengthMm() / 500.0) {
                        out.add(String.format("Slow (%.1f s): raise %s or %s.", m.getDurationSec(), v, a));
                    }
                    break;
                }
                case HEADING:
                    if (m.getMaxHeadingOvershootDeg() > Math.max(2 * p.toleranceR, 5)) {
                        out.add(String.format("Overshot the turn by %.1f deg: raise rBr or lower rV.",
                                m.getMaxHeadingOvershootDeg()));
                    }
                    if (m.getDurationSec() > 3.0) {
                        out.add(String.format("Slow turn (%.1f s): raise rV or rA.", m.getDurationSec()));
                    }
                    break;
                case PATH:
                    if (m.getMaxOvershootMm() > 2 * p.toleranceXY) {
                        out.add(String.format("Overshot by %.0f mm at the end: raise hBr/vBr or lower hV/vV.",
                                m.getMaxOvershootMm()));
                    }
                    out.add("Corners too wide? Lower targetR. Wobbling along the line? Raise targetR or lower targetT.");
                    break;
            }

            if (out.isEmpty()) out.add("Looks good - no change needed.");
            return out;
        }
    }

    static final class GlideAdvice {
        private GlideAdvice() {
        }

        public static final double MIN_SPEED = 200.0;

        public static final double TOLERANCE = 0.15;

        private static final double MIN_ACTUAL_MM = 5.0;

        public static List<String> advise(String setting, double speedMmS, double actualMm, double predictedMm,
                                          double currentDecel) {
            List<String> out = new ArrayList<>();
            if (!(speedMmS >= MIN_SPEED)) {
                out.add(String.format("Speed was only %.0f mm/s at the cut (need %.0f). Check the localization, then run again.",
                        Double.isFinite(speedMmS) ? speedMmS : 0.0, MIN_SPEED));
                return out;
            }
            if (!Double.isFinite(actualMm) || !Double.isFinite(predictedMm)) {
                out.add("Bad glide measurement (non-finite pose or prediction). Check localization and run again.");
                return out;
            }
            double actual = Math.max(MIN_ACTUAL_MM, Math.abs(actualMm));
            double predicted = Math.abs(predictedMm);
            double suggested = Math.round(speedMmS * speedMmS / (2.0 * actual) / 10.0) * 10.0;

            if (Math.abs(predicted - actual) <= TOLERANCE * actual) {
                out.add(String.format("%s is good: coasted %.0f mm, predicted %.0f mm. No change.", setting, actual, predicted));
            } else {
                out.add(String.format("Coasted %.0f mm but %s predicted %.0f mm: set %s to %.0f (now %.0f).",
                        actual, setting, predicted, setting, suggested, currentDecel));
            }
            return out;
        }
    }

    static final class LocalizationDiagnosis {
        private LocalizationDiagnosis() {
        }

        public static final double MIN_MOVE_MM = 80;
        public static final double MIN_TURN_DEG = 30;

        public static final class Result {
            public final boolean ok;
            public final String message;

            Result(boolean ok, String message) {
                this.ok = ok;
                this.message = message;
            }

            @Override public String toString() {
                return (ok ? "PASS " : "FAIL ") + message;
            }
        }

        public static Result forward(double dx, double dy) {
            return axis(dx, dy, "forward", 'y');
        }

        public static Result right(double dx, double dy) {
            return axis(dx, dy, "right", 'x');
        }

        private static Result axis(double dx, double dy, String direction, char expected) {
            double main = Math.hypot(dx, dy);
            if (!(main >= MIN_MOVE_MM)) {
                return new Result(false, "Pose barely changed (" + fmt(main) + " mm) pushing " + direction
                        + ": check the pods/Pinpoint are connected and the wheels touch the floor.");
            }
            double got = expected == 'y' ? dy : dx;
            double other = expected == 'y' ? dx : dy;
            String gotAxis = expected == 'y' ? "Y" : "X";
            String otherAxis = expected == 'y' ? "X" : "Y";

            if (Math.abs(other) > Math.abs(got) * 2) {
                if (expected == 'y' && Math.abs(other) > 0) {
                    return new Result(false, "Pushing forward changed X (" + fmt(dx) + " mm) instead of Y. "
                        + "Your localization has forward = X. For a Pinpoint mounted with its +X pointing right, set "
                            + ".forwardIsX(false) on pinpointConstants (default is true; if already false, remove it); "
                            + "for two dead wheels, swap the two encoders.");
                }
                return new Result(false, "Sliding right changed " + otherAxis + " instead of " + gotAxis
                        + " (" + fmt(dx) + ", " + fmt(dy) + "). The axes are swapped: check the pod ports/offsets.");
            }
            if (got < 0) {
                return new Result(false, "Moving " + direction + " made " + gotAxis + " go DOWN (" + fmt(got)
                        + " mm). Flip that encoder's direction (Pinpoint EncoderDirection or .encoderDirections(...)).");
            }
            if (Math.abs(other) > 0.35 * Math.abs(got)) {
                return new Result(true, direction + " OK, but it also moved " + fmt(other) + " mm on " + otherAxis
                        + ": that may just be your push, otherwise check the pod offsets.");
            }
            return new Result(true, direction + " = +" + gotAxis + " (" + fmt(got) + " mm)  OK");
        }
        public static Result counterClockwise(double beforeDeg, double afterDeg) {
            double d = MathUtil.angleDiffDeg(afterDeg, beforeDeg);
            if (!(Math.abs(d) >= MIN_TURN_DEG)) {
                return new Result(false, "Heading barely changed (" + fmt(d) + " deg): check the IMU / Pinpoint.");
            }
            if (d < 0) {
                return new Result(false, "Turning counter-clockwise made the heading go DOWN (" + fmt(d)
                        + " deg). Heading must increase counter-clockwise: check the hub orientation "
                        + "(logo/USB directions) or the Pinpoint mounting.");
            }
            return new Result(true, "counter-clockwise = heading UP (" + fmt(d) + " deg)  OK");
        }

        private static String fmt(double v) {
            return String.format("%.0f", snap(v, 0.5));
        }

    }

}
