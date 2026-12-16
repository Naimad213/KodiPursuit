package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.concurrent.locks.LockSupport;
import java.util.function.BooleanSupplier;

/**
 * Runs the real follower timer against a fake drive and a fake localization (no hardware) to check what happens when
 * things go wrong: an Error thrown by the drive, kill() while driving, execute() called twice, shutdown() called twice,
 * and the timer thread disappearing by itself once a path has ended.
 */
public class KodiPathingTest {
    private static final class FakeDrive implements KodiDrive {
        final AtomicInteger fieldCalls = new AtomicInteger();
        final AtomicInteger stopCalls = new AtomicInteger();
        final AtomicReference<Thread> thread = new AtomicReference<>();
        volatile Error toThrow;

        @Override
        public void init(HardwareMap hw, String fl, String fr, String bl, String br,
                         boolean flRev, boolean frRev, boolean blRev, boolean brRev) {
        }

        @Override
        public void driveRobotCentric(double x, double y, double r) {
        }

        @Override
        public void driveFieldCentric(double x, double y, double r, double heading) {
            thread.set(Thread.currentThread());
            fieldCalls.incrementAndGet();
            if (toThrow != null) throw toThrow;
        }

        @Override
        public void stop() {
            stopCalls.incrementAndGet();
        }
    }

    private static final class FakeLocalization implements KodiLocalization {
        @Override public void startOdometry() { }
        @Override public void updateLocalization() { }
        @Override public void killLocalizationThread() { }
        @Override public void printTelemetry(Telemetry telemetry) { }
        @Override public Point getLocAsPoint() { return new Point(0, 0, 0); }
    }

    private final FakeDrive drive = new FakeDrive();
    private final KodiPathing pathing = new KodiPathing(drive, null, new FakeLocalization());
    private PursuitParams saved;

    @Before
    public void tuneTheConfig() {
        saved = KodiConfig.fill(new PursuitParams());
        KodiConfig.setPursuitConstants(0.7, 1.0, 300, 0.7, 1.0, 300, 0.3, 0.5, 30);
        KodiConfig.setTolerance(30, 3, 350, 1.5);
    }

    @After
    public void restoreTheConfigAndStop() {
        pathing.shutdown();
        KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                saved.rV, saved.rA, saved.rBr);
        KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
    }

    private static boolean waitFor(BooleanSupplier condition, long timeoutMs) {
        long end = System.nanoTime() + timeoutMs * 1_000_000L;
        while (System.nanoTime() < end) {
            if (condition.getAsBoolean()) return true;
            LockSupport.parkNanos(1_000_000L);
        }
        return condition.getAsBoolean();
    }

    private static void pause(long ms) {
        LockSupport.parkNanos(ms * 1_000_000L);
    }

    @Test
    public void anErrorThrownByTheDriveEndsTheRunAndStopsTheMotors() {
        drive.toThrow = new AssertionError("boom");
        pathing.goTo(2000, 0).execute();
        assertTrue(waitFor(pathing::finished, 3000));
        assertFalse(pathing.busy());
        assertTrue(drive.stopCalls.get() >= 1);
        assertTrue(pathing.getLastError().contains("boom"));
    }

    @Test
    public void killStopsTheMotorsAndNothingDrivesAfterwards() {
        pathing.goTo(2000, 0).execute();
        assertTrue(waitFor(() -> drive.fieldCalls.get() > 3, 3000));
        pathing.kill();
        int calls = drive.fieldCalls.get();
        assertTrue(drive.stopCalls.get() >= 1);
        assertTrue(pathing.finished());
        pause(100);
        assertEquals(calls, drive.fieldCalls.get());
        assertEquals(PathStatus.KILLED, pathing.status());
    }

    @Test
    public void aSecondExecuteWhileRunningStartsNothingNew() {
        pathing.goTo(2000, 0).execute();
        pathing.goTo(0, 2000).execute();
        assertTrue(waitFor(() -> drive.fieldCalls.get() > 3, 3000));
        assertEquals(0, pathing.waypointIndex());
        pathing.kill();
        int calls = drive.fieldCalls.get();
        pause(100);
        assertEquals(calls, drive.fieldCalls.get());
    }

    @Test
    public void shutdownTwiceIsHarmlessAndTheTimerThreadEnds() {
        pathing.goTo(2000, 0).execute();
        assertTrue(waitFor(() -> drive.thread.get() != null, 3000));
        Thread timer = drive.thread.get();
        pathing.shutdown();
        pathing.shutdown();
        assertTrue(pathing.finished());
        assertTrue(waitFor(() -> !timer.isAlive(), 3000));
    }

    @Test
    public void theTimerThreadDiesByItselfOnceThePathHasEnded() {
        pathing.goTo(0, 0, 0).execute();
        assertTrue(waitFor(() -> pathing.finished() && drive.thread.get() != null, 3000));
        Thread timer = drive.thread.get();
        assertEquals(PathStatus.FINISHED, pathing.status());
        assertTrue(waitFor(() -> !timer.isAlive(), 4000));
    }

    @Test
    public void lockoutAndShutdownRefuseSubsequentExecute() {
        pathing.lockout();
        pathing.goTo(1000, 0).execute();
        pause(60);
        assertEquals(0, drive.fieldCalls.get());
        assertTrue(pathing.finished());

        KodiPathing second = new KodiPathing(drive, null, new FakeLocalization());
        second.shutdown();
        second.goTo(1000, 0).execute();
        pause(60);
        assertEquals(0, drive.fieldCalls.get());
        assertTrue(second.finished());
    }
}
