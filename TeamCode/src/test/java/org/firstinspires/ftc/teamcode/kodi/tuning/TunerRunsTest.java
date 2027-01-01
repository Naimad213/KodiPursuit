package org.firstinspires.ftc.teamcode.kodi.tuning;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.GlideTune;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.KalmanTune;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.LineTune;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.SquareTest;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.ToleranceAdvice;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.ToleranceTest;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.TuningAdvice;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.MotionState;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiLocalizationHardware;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiMecanumDrive;
import org.firstinspires.ftc.teamcode.kodi.wrappers.KodiRobot;
import org.firstinspires.ftc.teamcode.kodi.wrappers.LynxHubManager;
import org.firstinspires.ftc.teamcode.kodi.wrappers.PowerBudgeter;
import org.junit.Test;

import java.lang.reflect.Constructor;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/*
 * MOD LOG
 * - 2027-01-01 | repeatable-tests | test | TunerRunsTest: square same path each A, line farther end + turn first, tolerance new start, glide order, restart hint.
 * - 2027-01-01 | bughunt-fixes | test | TunerRunsTest: tolerance keep start after bad return, square 90 turn overshoot judged.
 * - 2027-01-01 | pre-release | pre-release | TunerRunsTest: add GlideTune DRIVE/COAST localization loss and RESTART recovery tests.
 */

/**
 * Checks what the square, line and tolerance tuning tests queue on KodiPursuit when A is pressed again, the glide run
 * order, the restart hint after lost localization, and the tolerance advice.
 */
public class TunerRunsTest {
    private static final class RecordingPursuit extends KodiPursuit {
        final List<String> calls = new ArrayList<>();
        boolean finished = true;
        PathStatus status = PathStatus.FINISHED;
        int waypoint = -1;

        @Override public KodiPursuit goTo(double x, double y) {
            calls.add(Math.round(x) + "," + Math.round(y));
            return this;
        }

        @Override public KodiPursuit goTo(double x, double y, double theta) {
            calls.add(Math.round(x) + "," + Math.round(y) + "," + Math.round(theta));
            return this;
        }

        @Override public KodiPursuit execute() {
            calls.add("execute");
            return this;
        }

        @Override public void printTelemetry() { }

        @Override public boolean finished() { return finished; }

        @Override public boolean busy() { return !finished; }

        @Override public boolean nearTarget(double radiusMm) { return false; }

        @Override public PathStatus status() { return status; }

        @Override public int waypointIndex() { return waypoint; }

        @Override public void kill() { }

        @Override public void shutdown() { }
    }

    private static final class StubLocalization extends KodiLocalizationHardware {
        MotionState current = MotionState.still(new Point(0, 0, 0));
        boolean healthy = true;
        String problem = "no new pose for over 250 ms";

        @Override public boolean isHealthy() { return healthy; }

        @Override public String getLastProblem() { return problem; }

        @Override public Point getLocAsPoint() { return current.pose; }

        @Override public MotionState getMotion() { return current; }
    }

    private static final class RecordingDrive extends KodiMecanumDrive {
        int drives;
        int stops;

        @Override public synchronized void driveRobotCentric(double x, double y, double r) {
            drives++;
        }

        @Override public synchronized void stop() {
            stops++;
        }
    }

    private static KodiRobot robotWith(KodiPursuit pursuit, KodiLocalizationHardware loc) throws Exception {
        return robotWith(pursuit, null, loc);
    }

    private static KodiRobot robotWith(KodiPursuit pursuit, KodiMecanumDrive drive, KodiLocalizationHardware loc)
            throws Exception {
        Constructor<KodiRobot> c = KodiRobot.class.getDeclaredConstructor(
                KodiPursuit.class, KodiMecanumDrive.class, KodiLocalizationHardware.class,
                LynxHubManager.class, PowerBudgeter.class, Telemetry.class,
                HardwareMap.class, List.class);
        c.setAccessible(true);
        return c.newInstance(pursuit, drive, loc, null, new PowerBudgeter(), null, null, Collections.emptyList());
    }

    private static Telemetry recordingTelemetry(List<String> lines) {
        return (Telemetry) Proxy.newProxyInstance(
                Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class},
                (proxy, method, args) -> {
                    String name = method.getName();
                    if ("addData".equals(name) && args != null && args.length >= 2) {
                        if (args.length == 3 && args[1] instanceof String && args[2] instanceof Object[]) {
                            lines.add(args[0] + ": " + String.format((String) args[1], (Object[]) args[2]));
                        } else {
                            lines.add(args[0] + ": " + args[1]);
                        }
                    } else if ("addLine".equals(name) && args != null && args.length == 1) {
                        lines.add(String.valueOf(args[0]));
                    }
                    if (method.getReturnType() == boolean.class) return false;
                    if (method.getReturnType() == int.class) return 0;
                    return null;
                });
    }

    private final RecordingPursuit kodiPursuit = new RecordingPursuit();

    private static final String SQUARE = "[0,0,0, 0,600, 600,600, 600,0, 0,0,90, 0,0,0, execute]";

    private static void press(KodiTuner.TunerTest test, KodiRobot robot, Telemetry tel) {
        Gamepad gp = new Gamepad();
        test.loop(robot, gp, tel);
        gp.a = true;
        test.loop(robot, gp, tel);
        gp.a = false;
        test.loop(robot, gp, tel);
    }

    @Test
    public void everySquarePressQueuesTheSamePathFromHomeEvenAfterAFailedRun() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        try {
            KodiConfig.setPursuitConstants(0.5, 1.0, 200, 0.5, 1.0, 200, 0.3, 0.5, 30);
            KodiConfig.setTolerance(20, 4, 300, 1.5);
            StubLocalization loc = new StubLocalization();
            KodiRobot robot = robotWith(kodiPursuit, loc);
            List<String> lines = new ArrayList<>();
            Telemetry tel = recordingTelemetry(lines);
            SquareTest square = new SquareTest();
            square.start(robot);

            press(square, robot, tel);
            assertEquals(SQUARE, kodiPursuit.calls.toString());
            assertEquals(TuningAdvice.Kind.PATH, square.kind());

            loc.current = MotionState.still(new Point(3, -4, 1));
            kodiPursuit.calls.clear();
            kodiPursuit.status = PathStatus.TIMED_OUT;
            press(square, robot, tel);
            assertEquals(SQUARE, kodiPursuit.calls.toString());

            loc.current = MotionState.still(new Point(300, 600, 40));
            kodiPursuit.calls.clear();
            kodiPursuit.status = PathStatus.FINISHED;
            press(square, robot, tel);
            assertEquals(SQUARE, kodiPursuit.calls.toString());

            square.stop(robot);
            square.start(robot);
            kodiPursuit.calls.clear();
            press(square, robot, tel);
            assertTrue(kodiPursuit.calls.toString(), kodiPursuit.calls.toString().startsWith("[300,600,0, 300,1200,"));
        } finally {
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }

    @Test
    public void lostLocalizationAsksForARestartOnlyWhenUnhealthy() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        try {
            KodiConfig.setPursuitConstants(0.5, 1.0, 200, 0.5, 1.0, 200, 0.3, 0.5, 30);
            KodiConfig.setTolerance(20, 4, 300, 1.5);
            for (boolean healthy : new boolean[]{true, false}) {
                StubLocalization loc = new StubLocalization();
                loc.healthy = healthy;
                kodiPursuit.status = PathStatus.LOCALIZATION_LOST;
                KodiRobot robot = robotWith(kodiPursuit, loc);
                List<String> lines = new ArrayList<>();
                SquareTest square = new SquareTest();
                square.start(robot);
                press(square, robot, recordingTelemetry(lines));
                assertEquals(lines.toString(), !healthy,
                        lines.stream().anyMatch(l -> l.contains("restart the OpMode")));
            }
        } finally {
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }

    @Test
    public void theLineDrivesToTheFartherEndAfterARunThatStoppedMidway() {
        LineTune forward = new LineTune(TuningAdvice.Kind.FORWARD);
        double[] out = forward.queue(kodiPursuit, new Point(100, 200, 0), 0);
        double[] fromNearFarEnd = forward.queue(kodiPursuit, new Point(110, 900, 2), 1);
        double[] fromNearOrigin = forward.queue(kodiPursuit, new Point(100, 500, 358), 2);
        assertEquals("[100,1200,0, 100,200,0, 100,1200,0]", kodiPursuit.calls.toString());
        assertArrayEquals(new double[]{100, 1200, 0}, out, 1e-9);
        assertArrayEquals(new double[]{100, 200, 0}, fromNearFarEnd, 1e-9);
        assertArrayEquals(out, fromNearOrigin, 1e-9);
    }

    @Test
    public void theStrafeLineTurnsToZeroFirstWhenTheHeadingIsOff() {
        LineTune strafe = new LineTune(TuningAdvice.Kind.STRAFE);
        double[] target = strafe.queue(kodiPursuit, new Point(50, 60, 90), 0);
        assertEquals("[50,60,0, 1050,60,0]", kodiPursuit.calls.toString());
        assertArrayEquals(new double[]{1050, 60, 0}, target, 1e-9);
    }

    @Test
    public void theGlideRunsComeBackBeforeSwitchingAxis() {
        StringBuilder order = new StringBuilder();
        for (int run = 0; run < 5; run++) {
            order.append(GlideTune.strafe(run) ? 'S' : 'F').append(GlideTune.sign(run) > 0 ? '+' : '-').append(' ');
        }
        assertEquals("F+ F- S+ S- F+ ", order.toString());
    }

    @Test
    public void glideTuneLocalizationLossDuringDriveStopsAndClearsRestartOnRecovery() throws Exception {
        double[] now = {0.0};
        StubLocalization loc = new StubLocalization();
        loc.problem = "Pinpoint status: FAULT_BAD_READ";
        RecordingDrive drive = new RecordingDrive();
        KodiRobot robot = robotWith(kodiPursuit, drive, loc);
        List<String> lines = new ArrayList<>();
        Telemetry tel = recordingTelemetry(lines);
        GlideTune glide = new GlideTune(() -> now[0]);
        Gamepad gp = new Gamepad();

        glide.start(robot);
        glide.loop(robot, gp, tel);
        gp.a = true;
        glide.loop(robot, gp, tel);
        gp.a = false;

        loc.healthy = false;
        drive.stops = 0;
        lines.clear();
        now[0] = 0.2;
        glide.loop(robot, gp, tel);
        assertTrue("drive must stop on DRIVE fault", drive.stops > 0);
        assertTrue("expected fault line: " + lines,
                lines.stream().anyMatch(l -> l.contains("Localization fault: Pinpoint status: FAULT_BAD_READ")));
        assertTrue("expected RESTART while unhealthy: " + lines,
                lines.stream().anyMatch(l -> l.contains("restart the OpMode")));
        assertFalse("must not print glide advice on DRIVE fault: " + lines,
                lines.stream().anyMatch(l -> l.contains("glideDecel")));

        lines.clear();
        glide.loop(robot, gp, tel);
        assertTrue("run must not advance after DRIVE fault: " + lines,
                lines.stream().anyMatch(l -> l.contains("Next run: forward (+)")));
        assertTrue("RESTART must remain while unhealthy: " + lines,
                lines.stream().anyMatch(l -> l.contains("restart the OpMode")));

        loc.healthy = true;
        lines.clear();
        glide.loop(robot, gp, tel);
        assertFalse("RESTART must clear when localization recovers: " + lines,
                lines.stream().anyMatch(l -> l.contains("restart the OpMode")));
        assertTrue("run must stay at forward (+): " + lines,
                lines.stream().anyMatch(l -> l.contains("Next run: forward (+)")));
    }

    @Test
    public void glideTuneLocalizationLossDuringCoastDoesNotAdviseOrAdvanceRun() throws Exception {
        double[] now = {0.0};
        StubLocalization loc = new StubLocalization();
        loc.problem = "no new pose for over 250 ms";
        RecordingDrive drive = new RecordingDrive();
        KodiRobot robot = robotWith(kodiPursuit, drive, loc);
        List<String> lines = new ArrayList<>();
        Telemetry tel = recordingTelemetry(lines);
        GlideTune glide = new GlideTune(() -> now[0]);
        Gamepad gp = new Gamepad();

        glide.start(robot);
        glide.loop(robot, gp, tel);
        gp.a = true;
        glide.loop(robot, gp, tel);
        gp.a = false;

        now[0] = 0.65;
        loc.current = new MotionState(new Point(0, 300, 0), 0, 500, 0, 0, 500, new Point(0, 360, 0));
        glide.loop(robot, gp, tel);

        now[0] = 1.0;
        loc.current = MotionState.still(new Point(0, 300, 0));
        loc.healthy = false;
        drive.stops = 0;
        lines.clear();
        glide.loop(robot, gp, tel);
        assertTrue("drive must stop on COAST fault", drive.stops > 0);
        assertTrue("expected fault line: " + lines,
                lines.stream().anyMatch(l -> l.contains("Localization fault: no new pose for over 250 ms")));
        assertTrue("expected RESTART while unhealthy: " + lines,
                lines.stream().anyMatch(l -> l.contains("restart the OpMode")));
        assertFalse("must not compute bogus glide advice on COAST fault: " + lines,
                lines.stream().anyMatch(l -> l.contains("glideDecel")));

        lines.clear();
        glide.loop(robot, gp, tel);
        assertTrue("run must not advance after COAST fault: " + lines,
                lines.stream().anyMatch(l -> l.contains("Next run: forward (+)")));

        loc.healthy = true;
        lines.clear();
        glide.loop(robot, gp, tel);
        assertFalse("RESTART must clear when localization recovers: " + lines,
                lines.stream().anyMatch(l -> l.contains("restart the OpMode")));

        glide.start(robot);
        loc.healthy = false;
        lines.clear();
        glide.loop(robot, gp, tel);
        assertFalse("start() must reset lostLocalization flag: " + lines,
                lines.stream().anyMatch(l -> l.contains("restart the OpMode")));
    }

    private String hop(ToleranceTest test, KodiRobot robot, double x, double y, PathStatus status) {
        ((StubLocalization) robot.localization()).current = MotionState.still(new Point(x, y, 0));
        kodiPursuit.calls.clear();
        kodiPursuit.status = status;
        press(test, robot, recordingTelemetry(new ArrayList<>()));
        return kodiPursuit.calls.get(0);
    }

    @Test
    public void theToleranceHopKeepsItsStartUntilAReturnFinishes() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        try {
            KodiConfig.setPursuitConstants(0.5, 1.0, 200, 0.5, 1.0, 200, 0.3, 0.5, 30);
            KodiConfig.setTolerance(20, 4, 300, 1.5);
            KodiRobot robot = robotWith(kodiPursuit, new StubLocalization());
            ToleranceTest test = new ToleranceTest();
            test.start(robot);
            assertEquals("0,400,45", hop(test, robot, 0, 0, PathStatus.FINISHED));
            assertEquals("0,0,0", hop(test, robot, 0, 400, PathStatus.TIMED_OUT));
            assertEquals("0,400,45", hop(test, robot, 0, 200, PathStatus.TIMED_OUT));
            assertEquals("0,0,0", hop(test, robot, 0, 300, PathStatus.FINISHED));
            assertEquals("900,450,45", hop(test, robot, 900, 50, PathStatus.LOCALIZATION_LOST));
            assertEquals("900,50,0", hop(test, robot, 900, 250, PathStatus.FINISHED));
        } finally {
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }

    @Test
    public void theSquareJudgesTheOvershootOfItsNinetyDegreeTurn() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        try {
            KodiConfig.setPursuitConstants(0.5, 1.0, 200, 0.5, 1.0, 200, 0.3, 0.5, 30);
            KodiConfig.setTolerance(20, 4, 300, 1.5);
            StubLocalization loc = new StubLocalization();
            KodiRobot robot = robotWith(kodiPursuit, loc);
            List<String> lines = new ArrayList<>();
            Telemetry tel = recordingTelemetry(lines);
            SquareTest square = new SquareTest();
            square.start(robot);
            kodiPursuit.finished = false;
            press(square, robot, tel);
            kodiPursuit.waypoint = 4;
            loc.current = MotionState.still(new Point(0, 0, 105));
            square.loop(robot, new Gamepad(), tel);
            kodiPursuit.waypoint = 5;
            loc.current = MotionState.still(new Point(0, 0, 0));
            kodiPursuit.finished = true;
            lines.clear();
            square.loop(robot, new Gamepad(), tel);
            assertTrue(lines.toString(), lines.stream().anyMatch(l -> l.contains("turn overshoot 15.0 deg")));
            assertTrue(lines.toString(), lines.stream().anyMatch(l -> l.contains("raise rBr")));
        } finally {
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }

    private static List<String> advise(PathStatus status, double xy, double heading, double settle, double total) {
        return ToleranceAdvice.advise(status, xy, heading, settle, total, 20, 4);
    }

    @Test
    public void aTimeOutOrAnUnfinishedRunGivesOneLine() {
        List<String> timedOut = advise(PathStatus.TIMED_OUT, 500, 90, 3, 9);
        assertEquals(1, timedOut.size());
        assertTrue(timedOut.get(0), timedOut.get(0).startsWith("TIMED OUT"));
        List<String> killed = advise(PathStatus.KILLED, 500, 90, 3, 9);
        assertEquals(1, killed.size());
        assertTrue(killed.get(0), killed.get(0).contains("did not finish"));
    }

    @Test
    public void aSlowRunIsReportedForSettlingOrTotalTime() {
        for (List<String> slow : java.util.Arrays.asList(advise(PathStatus.FINISHED, 1, 1, 1.5, 2),
                advise(PathStatus.FINISHED, 1, 1, 0.1, 4.5))) {
            assertEquals(1, slow.size());
            assertTrue(slow.get(0), slow.get(0).startsWith("Slow"));
        }
    }

    @Test
    public void missingEitherToleranceNamesTheBrakeDistance() {
        List<String> out = advise(PathStatus.FINISHED, 35, 6, 0.2, 2);
        assertEquals(2, out.size());
        assertTrue(out.get(0), out.get(0).contains("vBr"));
        assertTrue(out.get(1), out.get(1).contains("rBr"));
    }

    @Test
    public void goodRunsSayHowFarInsideTheyAre() {
        assertTrue(advise(PathStatus.FINISHED, 10, 2, 0.2, 2).get(0).startsWith("Well inside"));
        assertTrue(advise(PathStatus.FINISHED, 15, 1, 0.2, 2).get(0).startsWith("Inside tolerance"));
        assertTrue(advise(PathStatus.FINISHED, 5, 3, 0.2, 2).get(0).startsWith("Inside tolerance"));
    }

    @Test
    public void aKeptHeadingIsNotJudged() {
        List<String> good = advise(PathStatus.FINISHED, 5, Double.NaN, 0.2, 2);
        assertEquals(1, good.size());
        assertTrue(good.get(0), good.get(0).startsWith("Well inside"));
        List<String> off = advise(PathStatus.FINISHED, 35, Double.NaN, 0.2, 2);
        assertEquals(1, off.size());
        assertTrue(off.get(0), off.get(0).contains("toleranceXY"));
    }

    @Test
    public void toleranceTestFinishesImmediatelyOnNonFinishedOutcomeWithoutSettling() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        try {
            KodiConfig.setPursuitConstants(0.5, 1.0, 200, 0.5, 1.0, 200, 0.3, 0.5, 30);
            KodiConfig.setTolerance(20, 4, 300, 1.5);

            for (PathStatus nonFinished : new PathStatus[]{
                    PathStatus.TIMED_OUT, PathStatus.LOCALIZATION_LOST, PathStatus.KILLED, PathStatus.NOT_TUNED}) {
                RecordingPursuit pursuit = new RecordingPursuit();
                pursuit.finished = false;
                pursuit.status = PathStatus.RUNNING;
                StubLocalization loc = new StubLocalization();
                Point p = new Point(0, 0, 0);
                loc.current = new MotionState(p, 500, 0, 90, 500, 0, p);
                KodiRobot robot = robotWith(pursuit, loc);

                ToleranceTest test = new ToleranceTest();
                Gamepad gp = new Gamepad();
                List<String> lines = new ArrayList<>();
                Telemetry tel = recordingTelemetry(lines);

                test.start(robot);
                gp.a = false;
                test.loop(robot, gp, tel);
                gp.a = true;
                test.loop(robot, gp, tel);

                lines.clear();
                gp.a = false;
                pursuit.finished = true;
                pursuit.status = nonFinished;
                test.loop(robot, gp, tel);

                boolean hasLastRun = false, hasSettling = false, hasZeroSettle = false;
                for (String line : lines) {
                    if (line.startsWith("Last run: " + nonFinished)) hasLastRun = true;
                    if (line.startsWith("Settling:")) hasSettling = true;
                    if (line.contains("settled in 0.0 s")) hasZeroSettle = true;
                }
                assertTrue(nonFinished + " should finish immediately: " + lines, hasLastRun);
                assertFalse(nonFinished + " should not wait in Settling: " + lines, hasSettling);
                assertFalse(nonFinished + " should not print settled in 0.0 s: " + lines, hasZeroSettle);
            }
        } finally {
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }

    @Test
    public void toleranceTestWaitsWhileOmegaExceedsRestThreshold() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        try {
            KodiConfig.setPursuitConstants(0.5, 1.0, 200, 0.5, 1.0, 200, 0.3, 0.5, 30);
            KodiConfig.setTolerance(20, 4, 300, 1.5);

            RecordingPursuit pursuit = new RecordingPursuit();
            pursuit.finished = false;
            pursuit.status = PathStatus.RUNNING;
            StubLocalization loc = new StubLocalization();
            Point p = new Point(0, 400, 45);
            loc.current = new MotionState(p, 0, 0, 15.0, 0, 0, p);
            KodiRobot robot = robotWith(pursuit, loc);

            ToleranceTest test = new ToleranceTest();
            assertFalse(test.atRest(robot, 0.5));
            loc.current = new MotionState(p, 0, 0, -6.0, 0, 0, p);
            assertFalse(test.atRest(robot, 0.5));
            assertTrue(test.atRest(robot, 3.0));

            Gamepad gp = new Gamepad();
            List<String> lines = new ArrayList<>();
            Telemetry tel = recordingTelemetry(lines);

            test.start(robot);
            gp.a = false;
            test.loop(robot, gp, tel);
            gp.a = true;
            test.loop(robot, gp, tel);

            lines.clear();
            gp.a = false;
            pursuit.finished = true;
            pursuit.status = PathStatus.FINISHED;
            test.loop(robot, gp, tel);
            assertFalse("must wait while omega > REST_DEG_S: " + lines,
                    lines.stream().anyMatch(l -> l.startsWith("Last run:")));

            lines.clear();
            test.loop(robot, gp, tel);
            assertTrue("should show Settling while spinning: " + lines,
                    lines.stream().anyMatch(l -> l.startsWith("Settling:")));
            assertFalse("must still wait while spinning: " + lines,
                    lines.stream().anyMatch(l -> l.startsWith("Last run:")));

            loc.current = new MotionState(p, 0, 0, 2.0, 0, 0, p);
            assertTrue(test.atRest(robot, 0.5));
            lines.clear();
            test.loop(robot, gp, tel);
            assertTrue("should finish once omega < REST_DEG_S: " + lines,
                    lines.stream().anyMatch(l -> l.startsWith("Last run: FINISHED")));
        } finally {
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }

    @Test
    public void kalmanTuneGuardsInfiniteNoiseParameters() throws Exception {
        double savedQ = KodiConfig.kalmanQ;
        double savedR = KodiConfig.kalmanR;
        try {
            KodiConfig.kalmanQ = Double.POSITIVE_INFINITY;
            KodiConfig.kalmanR = 1.0;
            KodiRobot robot = robotWith(new RecordingPursuit(), new StubLocalization());
            List<String> lines = new ArrayList<>();
            KalmanTune tune = new KalmanTune();
            tune.start(robot);
            tune.loop(robot, new Gamepad(), recordingTelemetry(lines));
            assertTrue("expected OFF for infinite kalmanQ: " + lines,
                    lines.stream().anyMatch(l -> l.startsWith("Filter: OFF")));
        } finally {
            KodiConfig.kalmanQ = savedQ;
            KodiConfig.kalmanR = savedR;
        }
    }
}
