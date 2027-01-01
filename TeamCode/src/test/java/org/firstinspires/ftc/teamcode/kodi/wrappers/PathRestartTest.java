package org.firstinspires.ftc.teamcode.kodi.wrappers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.locks.LockSupport;

/*
 * MOD LOG
 * - 2027-01-01 | bughunt-fixes | test | PathRestartTest: new, old run no kill new one.
 */

/**
 * Checks that a timer step of a killed path, still waiting for the run lock, cannot cancel the path started after it.
 */
public class PathRestartTest {
    private static final class IdleDrive implements KodiDrive {
        @Override public void init(HardwareMap hw, String fl, String fr, String bl, String br,
                                   boolean flRev, boolean frRev, boolean blRev, boolean brRev) { }
        @Override public void driveRobotCentric(double x, double y, double r) { }
        @Override public void driveFieldCentric(double x, double y, double r, double heading) { }
        @Override public void stop() { }
    }

    private static final class StillLocalization implements KodiLocalization {
        @Override public void startOdometry() { }
        @Override public void updateLocalization() { }
        @Override public void killLocalizationThread() { }
        @Override public void printTelemetry(Telemetry telemetry) { }
        @Override public Point getLocAsPoint() { return new Point(0, 0, 0); }
    }

    private static void waitMs(long ms) {
        long end = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(ms);
        while (System.nanoTime() < end) LockSupport.parkNanos(end - System.nanoTime());
    }

    @Test
    public void theOldRunDoesNotCancelTheNewOne() throws Exception {
        PursuitParams saved = KodiConfig.fill(new PursuitParams());
        KodiPathing pathing = new KodiPathing(new IdleDrive(), null, new StillLocalization());
        try {
            KodiConfig.setPursuitConstants(0.7, 1.0, 300, 0.7, 1.0, 300, 0.3, 0.5, 30);
            KodiConfig.setTolerance(30, 3, 350, 1.5);
            Field field = KodiPathing.class.getDeclaredField("runLock");
            field.setAccessible(true);
            Object runLock = field.get(pathing);
            pathing.goTo(1000, 0).execute();
            waitMs(50);
            synchronized (runLock) {
                waitMs(30);
                pathing.kill();
                pathing.goTo(2000, 0).execute();
            }
            waitMs(100);
            assertTrue("the new path is not busy, status " + pathing.status(), pathing.busy());
            assertEquals(PathStatus.RUNNING, pathing.status());
        } finally {
            pathing.shutdown();
            KodiConfig.setPursuitConstants(saved.hV, saved.hA, saved.hBr, saved.vV, saved.vA, saved.vBr,
                    saved.rV, saved.rA, saved.rBr);
            KodiConfig.setTolerance(saved.toleranceXY, saved.toleranceR, saved.targetR, saved.targetT);
        }
    }
}
