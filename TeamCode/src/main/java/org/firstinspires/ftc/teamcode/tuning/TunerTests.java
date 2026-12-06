package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.command.Commands;
import org.firstinspires.ftc.teamcode.command.Scheduler;
import org.firstinspires.ftc.teamcode.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.math.PursuitMath;
import org.firstinspires.ftc.teamcode.util.KodiConfig;
import org.firstinspires.ftc.teamcode.util.KodiPID;
import org.firstinspires.ftc.teamcode.util.MotionState;
import org.firstinspires.ftc.teamcode.util.Point;
import org.firstinspires.ftc.teamcode.util.PursuitParams;
import org.firstinspires.ftc.teamcode.wrapper.KodiRobot;

import java.util.ArrayList;
import java.util.List;

/**
 * The built-in tests of the {@link KodiTuner} menu, in tuning order: 1 motor directions, 2 localization check, 3 forward
 * speed, 4 strafe speed, 5 heading, 6 square plus heading, 7 glide calibration, 8 self-check. Tests 3 to 6 drive a path,
 * measure it with {@link PathMetrics} and print {@link TuningAdvice}; test 7 prints {@link GlideAdvice}.
 */
public final class TunerTests {
    private TunerTests() {
    }

    public static List<TunerTest> all() {
        List<TunerTest> l = new ArrayList<>();
        l.add(new WheelTest());
        l.add(new LocalizationCheck());
        l.add(new LineTune(TuningAdvice.Kind.FORWARD));
        l.add(new LineTune(TuningAdvice.Kind.STRAFE));
        l.add(new HeadingTune());
        l.add(new SquareTest());
        l.add(new GlideTune());
        l.add(new SelfCheck());
        return l;
    }

    static final class WheelTest implements TunerTest {
        private long last;

        @Override public String name() { return "1. Motor directions"; }

        @Override public String instructions() {
            return "Hold Y = front-left, B = front-right, X = back-left, A = back-right. Each wheel must spin "
                    + "so the ROBOT WOULD MOVE FORWARD (lift the robot!). A wheel going backwards needs "
                    + ".reverseMotors(...). Then use the sticks: left stick = drive/strafe, right stick X = turn right.";
        }

        @Override public void start(KodiRobot r) { last = System.nanoTime(); }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            CachedMotor[] m = r.drive().getMotors();
            double dt = (System.nanoTime() - last) * 1e-9;
            last = System.nanoTime();
            boolean any = g.y || g.b || g.x || g.a;
            if (any) {
                m[0].setTargetPower(g.y ? 0.3 : 0);
                m[1].setTargetPower(g.b ? 0.3 : 0);
                m[2].setTargetPower(g.x ? 0.3 : 0);
                m[3].setTargetPower(g.a ? 0.3 : 0);
                for (CachedMotor c : m) c.flush(dt);
            } else {
                r.drive().driveRobotCentric(g.left_stick_x * 0.5, -g.left_stick_y * 0.5, g.right_stick_x * 0.4);
            }
            t.addData("Power FL / FR", "%.2f / %.2f", m[0].getLastAppliedPower(), m[1].getLastAppliedPower());
            t.addData("Power BL / BR", "%.2f / %.2f", m[2].getLastAppliedPower(), m[3].getLastAppliedPower());
            t.addData("Hub writes (sent / skipped)", "%d / %d", m[0].getHardwareWriteCount(), m[0].getDeadbandSkipCount());
            return false;
        }

        @Override public void stop(KodiRobot r) { r.drive().stop(); }
    }

    static final class LocalizationCheck implements TunerTest {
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
            t.addData("Pose", "x %.0f mm  y %.0f mm  heading %.1f deg", p.x, p.y, p.theta);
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

        @Override public void stop(KodiRobot r) { }
    }

    abstract static class RunTest implements TunerTest {
        protected final PursuitParams params = new PursuitParams();
        private PathMetrics metrics;
        private boolean running, prevA;
        private double t0;
        private List<String> advice = new ArrayList<>();
        private String status = "";

        protected abstract double[] queue(KodiPursuit f, Point start, int run);

        protected abstract TuningAdvice.Kind kind();

        private int run;

        @Override public void start(KodiRobot r) { running = false; prevA = true; advice.clear(); run = 0; status = ""; }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            boolean a = g.a && !prevA;
            prevA = g.a;
            Point p = r.pose();
            KodiPursuit f = r.follower();

            if (!running) {
                t.addLine("Clear space around the robot, then press A to run. Edit KodiConfig in FTC Dashboard "
                        + "between runs.");
                KodiConfig.fill(params);
                String missing = params.missing();
                if (!missing.isEmpty()) {
                    t.addLine("NOT TUNED: " + missing + " are 0. Set them above 0 in FTC Dashboard (KodiConfig); "
                            + "try 0.2 for the max powers, and a small distance such as 300 for targetR.");
                } else if (a) {
                    double[] target = queue(f, p, run++);
                    metrics = new PathMetrics(p, target[0], target[1], target[2]);
                    f.execute();
                    t0 = KodiPID.systemSeconds();
                    running = true;
                    advice.clear();
                }
            } else {
                metrics.record(p, KodiPID.systemSeconds() - t0);
                t.addData("Running", "wp %d  %.1f s", f.waypointIndex(), KodiPID.systemSeconds() - t0);
                if (f.finished()) {
                    running = false;
                    status = f.status().toString();
                    KodiConfig.fill(params);
                    advice = TuningAdvice.advise(kind(), f.status(), metrics, params);
                }
            }
            if (!advice.isEmpty()) {
                t.addData("Last run", "%s  overshoot %.0f mm  drift %.0f mm  turn overshoot %.1f deg  %.1f s",
                        status, metrics.getMaxOvershootMm(), metrics.getMaxCrossTrackMm(),
                        metrics.getMaxHeadingOvershootDeg(), metrics.getDurationSec());
                for (String s : advice) t.addLine("-> " + s);
            }
            return false;
        }

        @Override public void stop(KodiRobot r) { r.follower().kill(); }
    }

    static final class LineTune extends RunTest {
        private final TuningAdvice.Kind kind;

        LineTune(TuningAdvice.Kind kind) { this.kind = kind; }

        @Override public String name() {
            return kind == TuningAdvice.Kind.FORWARD ? "3. Tune forward speed (vV vA vBr)"
                    : "4. Tune strafe speed (hV hA hBr)";
        }

        @Override public String instructions() {
            return "Drives 1000 mm and back each run. Tune " + (kind == TuningAdvice.Kind.FORWARD ? "vV/vA/vBr" : "hV/hA/hBr")
                    + " in the Dashboard. Start with a low max speed, raise it until it overshoots, then raise the brake distance.";
        }

        @Override protected TuningAdvice.Kind kind() { return kind; }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            double d = (run % 2 == 0 ? 1 : -1) * 1000;
            double tx = kind == TuningAdvice.Kind.STRAFE ? s.x + d : s.x;
            double ty = kind == TuningAdvice.Kind.FORWARD ? s.y + d : s.y;
            f.goTo(tx, ty, s.theta);
            return new double[]{tx, ty, Double.NaN};
        }
    }

    static final class HeadingTune extends RunTest {
        @Override public String name() { return "5. Tune heading (rV rA rBr)"; }

        @Override public String instructions() {
            return "Turns 90 degrees left, then right, in place. Tune rV/rA/rBr in the Dashboard.";
        }

        @Override protected TuningAdvice.Kind kind() { return TuningAdvice.Kind.HEADING; }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            double th = MathUtil.normalizeDeg360(s.theta + (run % 2 == 0 ? 90 : -90));
            f.goTo(s.x, s.y, th);
            return new double[]{s.x, s.y, th};
        }
    }

    static final class SquareTest extends RunTest {
        @Override public String name() { return "6. Square + heading (targetR targetT)"; }

        @Override public String instructions() {
            return "Drives a 600 mm square and finishes turned 90 degrees. Corners cut too wide: lower targetR. "
                    + "Wobble on the legs: raise targetR or lower targetT.";
        }

        @Override protected TuningAdvice.Kind kind() { return TuningAdvice.Kind.PATH; }

        @Override protected double[] queue(KodiPursuit f, Point s, int run) {
            double th = MathUtil.normalizeDeg360(s.theta + 90);
            f.goTo(s.x, s.y + 600)
                    .goTo(s.x + 600, s.y + 600)
                    .goTo(s.x + 600, s.y)
                    .goTo(s.x, s.y, th);
            return new double[]{s.x, s.y, th};
        }
    }

    static final class GlideTune implements TunerTest {
        private static final double POWER = 0.5, DRIVE_SEC = 0.6, MAX_COAST_SEC = 3.0, STOPPED_MM_S = 30.0;

        private enum Phase { WAIT, DRIVE, COAST }

        private final PursuitParams params = new PursuitParams();
        private final double[] rb = new double[2];
        private List<String> advice = new ArrayList<>();
        private Phase phase = Phase.WAIT;
        private boolean prevA;
        private int run;
        private double t0, cutSpeed, predictedAlong, cutX, cutY, cutHeading;

        private boolean strafe() { return run % 2 == 1; }

        private double sign() { return (run / 2) % 2 == 0 ? 1 : -1; }

        @Override public String name() { return "7. Glide calibration"; }

        @Override public String instructions() {
            return "Needs about 1.5 m of free space. A = drive for 0.6 s at half power, cut the power and measure "
                    + "how far it coasts. Runs go forward, sideways, backwards, sideways. The hint tells you what to "
                    + "set glideDecelFwd / glideDecelStrafe to in the Dashboard.";
        }

        @Override public void start(KodiRobot r) {
            phase = Phase.WAIT;
            prevA = true;
            run = 0;
            advice.clear();
            r.drive().stop();
        }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            boolean a = g.a && !prevA;
            prevA = g.a;
            MotionState m = r.motion();
            double now = KodiPID.systemSeconds();
            int axis = strafe() ? 0 : 1;

            switch (phase) {
                case WAIT:
                    t.addLine("Next run: " + (strafe() ? "sideways " : "forward ") + (sign() > 0 ? "(+)" : "(-)")
                            + ". Clear the space, then press A.");
                    if (a) {
                        advice.clear();
                        phase = Phase.DRIVE;
                        t0 = now;
                    }
                    break;

                case DRIVE:
                    if (!r.localization().isHealthy()) {
                        r.drive().stop();
                        advice = new ArrayList<>();
                        advice.add("Localization fault: " + r.localization().getLastProblem());
                        phase = Phase.WAIT;
                        break;
                    }
                    r.drive().driveRobotCentric(strafe() ? sign() * POWER : 0, strafe() ? 0 : sign() * POWER, 0);
                    t.addData("Driving", "%.0f mm/s", m.speed());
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
                    r.drive().stop();
                    t.addData("Coasting", "%.0f mm/s", m.speed());
                    if ((m.speed() < STOPPED_MM_S && now - t0 > 0.2) || now - t0 > MAX_COAST_SEC) {
                        PursuitMath.fieldToRobot(m.pose.x - cutX, m.pose.y - cutY, cutHeading, rb);
                        KodiConfig.fill(params);
                        advice = GlideAdvice.advise(strafe() ? "glideDecelStrafe" : "glideDecelFwd", cutSpeed,
                                Math.abs(rb[axis]), predictedAlong,
                                strafe() ? params.glideDecelStrafe : params.glideDecelFwd);
                        run++;
                        phase = Phase.WAIT;
                    }
                    break;
            }
            for (String s : advice) t.addLine("-> " + s);
            return false;
        }

        @Override public void stop(KodiRobot r) { r.drive().stop(); }
    }

    static final class SelfCheck implements TunerTest {
        private final List<String> lines = new ArrayList<>();
        private boolean prevA;

        @Override public String name() { return "8. Self-check (no movement)"; }

        @Override public String instructions() { return "Runs automatic checks. The robot must be still. A = run again."; }

        @Override public void start(KodiRobot r) { prevA = true; runChecks(r); }

        @Override public boolean loop(KodiRobot r, Gamepad g, Telemetry t) {
            if (g.a && !prevA) runChecks(r);
            prevA = g.a;
            for (String s : lines) t.addLine(s);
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
            add(p.isFinite(), "Pose is a real number", p.toString());
            add(r.localization().isReady() && r.localization().isHealthy(), "Localization ready and healthy",
                    r.localization().getLastProblem());

            MotionState ms = r.motion();
            add(ms.speed() < 50, "Speed is about 0 at rest", String.format("%.0f mm/s", ms.speed()));
            add(ms.glideDistance() < 5, "Predicted stop equals the pose at rest", String.format("%.1f mm apart", ms.glideDistance()));

            long c0 = r.localization().getUpdateCount();
            sleep(250);
            long c1 = r.localization().getUpdateCount();
            add(c1 - c0 >= 5, "Odometry thread alive", (c1 - c0) + " updates in 250 ms (expect about 25)");

            CachedMotor m = r.drive().getMotors()[0];
            r.drive().stop();
            long before = m.getHardwareWriteCount();
            for (int i = 0; i < 50; i++) r.drive().stop();
            add(m.getHardwareWriteCount() - before == 0, "Motor write caching",
                    "50 identical stop commands -> " + (m.getHardwareWriteCount() - before) + " hub writes");

            KodiPursuit f = r.follower();
            f.goTo(Double.NaN, 0).goTo(0, Double.POSITIVE_INFINITY);
            f.execute();
            sleep(150);
            add(f.finished(), "Follower ignores NaN waypoints and finishes", f.status().toString());

            Scheduler s = new Scheduler();
            int[] n = {0};
            s.schedule(Commands.sequence(Commands.runOnce(() -> n[0]++), Commands.waitSeconds(0.05), Commands.runOnce(() -> n[0]++)));
            for (int i = 0; i < 20; i++) s.tick(0.01);
            add(n[0] == 2 && s.isIdle(), "Command scheduler", "");
        }

        private static void sleep(long ms) {
            try {
                Thread.sleep(ms);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }

        @Override public void stop(KodiRobot r) { r.drive().stop(); }
    }
}
