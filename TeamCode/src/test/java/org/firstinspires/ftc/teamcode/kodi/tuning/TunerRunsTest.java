package org.firstinspires.ftc.teamcode.kodi.tuning;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.SquareTest;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.ToleranceAdvice;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.ToleranceTest;
import org.firstinspires.ftc.teamcode.kodi.tuning.KodiTuner.TuningAdvice;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Checks what the square and tolerance tuning tests queue on the follower, when the square moves on to its next run,
 * and the tolerance advice.
 */
public class TunerRunsTest {
    private static final class RecordingPursuit extends KodiPursuit {
        final List<String> calls = new ArrayList<>();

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

        @Override public boolean finished() { return true; }

        @Override public boolean busy() { return false; }

        @Override public boolean nearTarget(double radiusMm) { return false; }

        @Override public PathStatus status() { return PathStatus.FINISHED; }

        @Override public int waypointIndex() { return -1; }

        @Override public void kill() { }

        @Override public void shutdown() { }
    }

    private final RecordingPursuit follower = new RecordingPursuit();

    @Test
    public void theSquareHasFourLegsAndTheNextRunOnlyTurnsBack() {
        SquareTest square = new SquareTest();
        double[] target = square.queue(follower, new Point(0, 0, 0), 0);
        assertEquals("[0,600, 600,600, 600,0, 0,0,90]", follower.calls.toString());
        assertArrayEquals(new double[]{0, 0, 90}, target, 1e-9);
        assertEquals(TuningAdvice.Kind.PATH, square.kind());

        follower.calls.clear();
        target = square.queue(follower, new Point(0, 0, 90), 1);
        assertEquals("[0,0,0]", follower.calls.toString());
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
        double[] out = hop.queue(follower, new Point(100, 200, 350), 0);
        double[] back = hop.queue(follower, new Point(130, 590, 40), 1);
        double[] again = hop.queue(follower, new Point(90, 210, 0), 2);
        assertEquals("[100,600,35, 100,200,350, 100,600,35]", follower.calls.toString());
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
}
