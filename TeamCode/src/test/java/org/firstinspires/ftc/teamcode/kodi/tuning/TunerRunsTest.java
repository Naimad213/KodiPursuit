package org.firstinspires.ftc.teamcode.kodi.tuning;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.KalmanTune;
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

/**
 * Checks what the square and tolerance tuning tests queue on KodiPursuit, when the square moves on to its next run,
 * and the tolerance advice.
 */
public class TunerRunsTest {
    private static final class RecordingPursuit extends KodiPursuit {
        final List<String> calls = new ArrayList<>();
        boolean finished = true;
        PathStatus status = PathStatus.FINISHED;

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

        @Override public int waypointIndex() { return -1; }

        @Override public void kill() { }

        @Override public void shutdown() { }
    }

    private static final class StubLocalization extends KodiLocalizationHardware {
        MotionState current = MotionState.still(new Point(0, 0, 0));

        @Override public Point getLocAsPoint() { return current.pose; }

        @Override public MotionState getMotion() { return current; }
    }

    private static KodiRobot robotWith(KodiPursuit pursuit, KodiLocalizationHardware loc) throws Exception {
        Constructor<KodiRobot> c = KodiRobot.class.getDeclaredConstructor(
                KodiPursuit.class, KodiMecanumDrive.class, KodiLocalizationHardware.class,
                LynxHubManager.class, PowerBudgeter.class, Telemetry.class,
                HardwareMap.class, List.class);
        c.setAccessible(true);
        return c.newInstance(pursuit, null, loc, null, new PowerBudgeter(), null, null, Collections.emptyList());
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

    @Test
    public void theSquareHasFourLegsAndTheNextRunOnlyTurnsBack() {
        SquareTest square = new SquareTest();
        double[] target = square.queue(kodiPursuit, new Point(0, 0, 0), 0);
        assertEquals("[0,600, 600,600, 600,0, 0,0,90]", kodiPursuit.calls.toString());
        assertArrayEquals(new double[]{0, 0, 90}, target, 1e-9);
        assertEquals(TuningAdvice.Kind.PATH, square.kind());

        kodiPursuit.calls.clear();
        target = square.queue(kodiPursuit, new Point(0, 0, 90), 1);
        assertEquals("[0,0,0]", kodiPursuit.calls.toString());
        assertArrayEquals(new double[]{0, 0, 0}, target, 1e-9);
        assertEquals(TuningAdvice.Kind.HEADING, square.kind());
    }

    @Test
    public void theSquareMovesOnOnlyAfterAFinishedRun() {
        SquareTest square = new SquareTest();
        for (PathStatus status : PathStatus.values()) {
            assertEquals(status.name(), status == PathStatus.FINISHED ? 3 : 2, square.nextRun(2, status));
        }
    }

    @Test
    public void theToleranceHopGoesOutAndBackToTheFirstStart() {
        ToleranceTest hop = new ToleranceTest();
        double[] out = hop.queue(kodiPursuit, new Point(100, 200, 350), 0);
        double[] back = hop.queue(kodiPursuit, new Point(130, 590, 40), 1);
        double[] again = hop.queue(kodiPursuit, new Point(90, 210, 0), 2);
        assertEquals("[100,600,35, 100,200,350, 100,600,35]", kodiPursuit.calls.toString());
        assertArrayEquals(new double[]{100, 600, 35}, out, 1e-9);
        assertArrayEquals(new double[]{100, 200, 350}, back, 1e-9);
        assertArrayEquals(out, again, 1e-9);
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
                // Robot still moving fast and spinning fast; would fail atRest if checked.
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
            // Zero translational speed, but still spinning faster than 5 deg/s.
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

            // Path finishes while still rotating above REST_DEG_S -> must stay in Settling.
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

            // Angular velocity drops below 5 deg/s -> now at rest and finishes.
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
