package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.testutil.TestParams;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.math.PursuitMath;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/**
 * Closed-loop simulation of a mecanum robot (fake clock, the same field-to-robot rotation as the real drive) driving
 * whole paths through the controller: squares, final heading, timeouts, glitches and sign conventions.
 */
public class PursuitControllerTest {
    private static final double DT = 0.01;

    private final double[] now = {0};
    private final PursuitParams params = TestParams.tuned();
    private final PursuitController c = new PursuitController(() -> now[0]);

    private double x, y, heading;
    private boolean sawNaN = false;

    private List<Point> path(double... xyt) {
        List<Point> l = new ArrayList<>();
        for (int i = 0; i < xyt.length; i += 3) l.add(new Point(xyt[i], xyt[i + 1], xyt[i + 2]));
        return l;
    }

    private void begin(double sx, double sy, double sh, List<Point> p) {
        x = sx; y = sy; heading = sh;
        c.start(p, new Point(sx, sy, sh), params);
    }

    private PursuitController.Status run(double seconds) {
        double[] robot = new double[2];
        ChassisSpeeds rs = new ChassisSpeeds(), fs = new ChassisSpeeds();
        for (double t = 0; t < seconds && c.isRunning(); t += DT) {
            now[0] += DT;
            PursuitController.Output o = c.update(new Point(x, y, heading), params);
            if (Double.isNaN(o.x) || Double.isNaN(o.y) || Double.isNaN(o.r)) sawNaN = true;
            PursuitMath.fieldToRobot(o.x, o.y, o.heading, robot);
            rs.set(robot[0] * 1200, robot[1] * 1200, 0);
            rs.robotToFieldInto(Math.toRadians(heading), fs);
            x += fs.vx * DT;
            y += fs.vy * DT;
            heading = MathUtil.normalizeDeg360(heading - o.r * 400 * DT);
        }
        return c.status();
    }

    @Test
    public void anUntunedRobotRefusesToMoveAndNamesTheMissingValues() {
        PursuitParams zero = new PursuitParams();
        assertEquals("hV, vV, rV, targetR, targetT, toleranceXY, toleranceR", zero.missing());
        c.start(path(500, 0, Double.NaN), new Point(0, 0, 0), zero);
        assertEquals(PursuitController.Status.NOT_TUNED, c.status());
        assertFalse(c.isRunning());
        PursuitController.Output o = c.update(new Point(0, 0, 0), zero);
        assertEquals(0, o.x, 0);
        assertEquals(0, o.y, 0);
        assertEquals(0, o.r, 0);
        assertEquals(zero.missing(), c.notTunedReason());
    }

    @Test
    public void oneMissingValueIsEnoughToRefuse() {
        params.rV = 0;
        c.start(path(500, 0, Double.NaN), new Point(0, 0, 0), params);
        assertEquals(PursuitController.Status.NOT_TUNED, c.status());
        assertEquals("rV", c.notTunedReason());
        assertEquals("", TestParams.tuned().missing());
    }

    @Test
    public void emptyPathFinishesImmediately() {
        begin(0, 0, 0, new ArrayList<Point>());
        assertEquals(PursuitController.Status.FINISHED, c.status());
        assertFalse(c.isRunning());
    }

    @Test
    public void nonFiniteWaypointsAreDropped() {
        List<Point> p = path(Double.NaN, 100, Double.NaN, 500, 0, Double.NaN);
        begin(0, 0, 0, p);
        assertEquals(PursuitController.Status.RUNNING, c.status());
        assertEquals(PursuitController.Status.FINISHED, run(20));
    }

    @Test
    public void missingStartPoseIsReportedNotCrashed() {
        c.start(path(500, 0, Double.NaN), null, params);
        assertEquals(PursuitController.Status.LOCALIZATION_LOST, c.status());
        assertEquals(0, c.update(new Point(0, 0, 0), params).x, 0);
    }

    @Test
    public void straightHorizontalLine() {
        begin(0, 0, 0, path(1500, 0, 0));
        assertEquals(PursuitController.Status.FINISHED, run(20));
        assertEquals(1500, x, params.toleranceXY);
        assertEquals(0, y, params.toleranceXY);
        assertFalse(sawNaN);
    }

    @Test
    public void verticalLineWhichBrokeTheOldSlopeMath() {
        begin(0, 0, 0, path(0, 1500, 0));
        assertEquals(PursuitController.Status.FINISHED, run(20));
        assertEquals(0, x, params.toleranceXY);
        assertEquals(1500, y, params.toleranceXY);
    }

    @Test
    public void negativeDirections() {
        begin(0, 0, 0, path(-1200, -900, 0));
        assertEquals(PursuitController.Status.FINISHED, run(20));
        assertEquals(-1200, x, params.toleranceXY);
        assertEquals(-900, y, params.toleranceXY);
    }

    @Test
    public void squareWithFinalHeading() {
        begin(0, 0, 0, path(
                800, 0, Double.NaN,
                800, 800, Double.NaN,
                0, 800, Double.NaN,
                0, 0, 90));
        assertEquals(PursuitController.Status.FINISHED, run(40));
        assertEquals(0, x, params.toleranceXY);
        assertEquals(0, y, params.toleranceXY);
        assertEquals(90, heading, params.toleranceR);
        assertFalse(sawNaN);
    }

    @Test
    public void followsTheLineInsteadOfCuttingCorners() {
        begin(0, 0, 0, path(1500, 0, Double.NaN, 1500, 1500, 0));
        double worstOffLine = 0;
        double[] robot = new double[2];
        ChassisSpeeds rs = new ChassisSpeeds(), fs = new ChassisSpeeds();
        while (c.isRunning() && now[0] < 30) {
            now[0] += DT;
            PursuitController.Output o = c.update(new Point(x, y, heading), params);
            PursuitMath.fieldToRobot(o.x, o.y, o.heading, robot);
            rs.set(robot[0] * 1200, robot[1] * 1200, 0);
            rs.robotToFieldInto(Math.toRadians(heading), fs);
            x += fs.vx * DT;
            y += fs.vy * DT;
            if (x < 1100) worstOffLine = Math.max(worstOffLine, Math.abs(y));
        }
        assertTrue("strayed " + worstOffLine + " mm from the first leg", worstOffLine < 60);
    }

    @Test
    public void shortestRotationAcrossZero() {
        begin(0, 0, 350, path(0, 0, 10));
        PursuitController.Output o = c.update(new Point(0, 0, 350), params);
        assertEquals(20, o.errTheta, 1e-9);
        now[0] = 5;
        o = c.update(new Point(0, 0, 350), params);
        assertTrue("needs counter-clockwise, so r must be negative", o.r < 0);
        assertEquals(PursuitController.Status.FINISHED, begin2(350, 10));
        assertEquals(10, heading, params.toleranceR);
    }

    private PursuitController.Status begin2(double from, double to) {
        now[0] = 0;
        begin(0, 0, from, path(0, 0, to));
        return run(20);
    }

    @Test
    public void timeoutStopsAStuckRobot() {
        params.timeoutSec = 2;
        begin(0, 0, 0, path(1000, 0, 0));
        for (int i = 0; i < 400 && c.isRunning(); i++) {
            now[0] += DT;
            c.update(new Point(0, 0, 0), params);
        }
        assertEquals(PursuitController.Status.TIMED_OUT, c.status());
        PursuitController.Output o = c.update(new Point(0, 0, 0), params);
        assertEquals(0, o.x, 0);
        assertEquals(0, o.y, 0);
        assertEquals(0, o.r, 0);
    }

    @Test
    public void timeoutCanBeDisabled() {
        params.timeoutSec = 0;
        begin(0, 0, 0, path(1000, 0, 0));
        for (int i = 0; i < 5000; i++) {
            now[0] += DT;
            c.update(new Point(0, 0, 0), params);
        }
        assertEquals(PursuitController.Status.RUNNING, c.status());
    }

    @Test
    public void shortPoseGlitchIsRiddenOutLongOneAborts() {
        begin(0, 0, 0, path(1500, 0, 0));
        for (int i = 0; i < 20; i++) {
            now[0] += DT;
            PursuitController.Output o = c.update(new Point(Double.NaN, 0, 0), params);
            assertFalse(Double.isNaN(o.x));
        }
        assertEquals(PursuitController.Status.RUNNING, c.status());
        for (int i = 0; i < 100 && c.isRunning(); i++) {
            now[0] += DT;
            c.update(new Point(Double.NaN, Double.NaN, Double.NaN), params);
        }
        assertEquals(PursuitController.Status.LOCALIZATION_LOST, c.status());
    }

    @Test
    public void nullPoseCountsAsBad() {
        begin(0, 0, 0, path(1500, 0, 0));
        PursuitController.Output o = c.update(null, params);
        assertFalse(Double.isNaN(o.x));
    }

    @Test
    public void abortStopsOutput() {
        begin(0, 0, 0, path(1500, 0, 0));
        now[0] = 3;
        assertTrue(Math.abs(c.update(new Point(0, 0, 0), params).y) + Math.abs(c.update(new Point(0, 0, 0), params).x) > 0);
        c.abort(PursuitController.Status.KILLED);
        assertEquals(PursuitController.Status.KILLED, c.status());
        assertEquals(0, c.update(new Point(0, 0, 0), params).x, 0);
    }

    @Test
    public void badDashboardValuesDoNotCrash() {
        params.hBr = 0; params.vBr = 0; params.rBr = 0;
        params.hA = 0; params.targetR = 0; params.targetT = Double.NaN;
        begin(0, 0, 0, path(500, 500, 90));
        run(5);
        assertFalse(sawNaN);
    }
}
