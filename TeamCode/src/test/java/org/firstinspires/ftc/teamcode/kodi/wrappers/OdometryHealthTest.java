package org.firstinspires.ftc.teamcode.kodi.wrappers;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.LockSupport;

/*
 * MOD LOG
 * - 2027-01-01 | bughunt-fixes | test | OdometryHealthTest: new, stale pose, sick preUpdate, zero ticks, reason text.
 */

/**
 * Checks how the odometry reports trouble without hardware: a task that stops publishing poses, a failing pre-update
 * hook, a zero TICKS_PER_MM before and after the first pose.
 */
public class OdometryHealthTest {
    private final KodiLocalizationHardware loc = new KodiLocalizationHardware();
    private final CountDownLatch release = new CountDownLatch(1);
    private double savedTicksPerMm;

    @Before
    public void pretendToBeTwoWheel() throws Exception {
        savedTicksPerMm = KodiConfig.TICKS_PER_MM;
        Class<?> unsafeClass = Class.forName("sun.misc.Unsafe");
        Field holder = unsafeClass.getDeclaredField("theUnsafe");
        holder.setAccessible(true);
        Object imu = unsafeClass.getMethod("allocateInstance", Class.class).invoke(holder.get(null), KodiIMU.class);
        Field field = KodiLocalizationHardware.class.getDeclaredField("imu");
        field.setAccessible(true);
        field.set(loc, imu);
    }

    @After
    public void stopAndRestore() {
        release.countDown();
        loc.killLocalizationThread();
        KodiConfig.TICKS_PER_MM = savedTicksPerMm;
    }

    private void publishOnePose() throws Exception {
        Method publish = KodiLocalizationHardware.class.getDeclaredMethod("publish", double.class, double.class,
                double.class, double.class, double.class, double.class);
        publish.setAccessible(true);
        publish.invoke(loc, 10.0, 20.0, 0.0, 0.0, 0.0, 0.0);
    }

    private static void waitMs(long ms) {
        long end = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(ms);
        while (System.nanoTime() < end) LockSupport.parkNanos(end - System.nanoTime());
    }

    @Test
    public void aStalledOdometryTaskIsUnhealthy() throws Exception {
        publishOnePose();
        loc.setPreUpdate(() -> {
            try {
                release.await();
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        });
        loc.startOdometry();
        waitMs(500);
        assertFalse("no pose for 500 ms but isHealthy() is still true", loc.isHealthy());
    }

    @Test
    public void thePreUpdateHookKeepsItsFullRateWhenUnhealthy() {
        AtomicInteger count = new AtomicInteger();
        loc.setPreUpdate(() -> {
            count.incrementAndGet();
            throw new Error("hook failed");
        });
        loc.startOdometry();
        waitMs(300);
        assertTrue("preUpdate ran only " + count.get() + " times in 300 ms", count.get() > 15);
    }

    @Test
    public void aZeroTicksPerMmAfterAPoseIsAFailure() throws Exception {
        publishOnePose();
        KodiConfig.TICKS_PER_MM = 0;
        try {
            loc.updateLocalization();
        } catch (RuntimeException expected) {
            return;
        }
        fail("updateLocalization did not throw with TICKS_PER_MM 0 after a pose was published");
    }

    @Test
    public void telemetryGivesTheReasonBeforeTheFirstPose() {
        KodiConfig.TICKS_PER_MM = 0;
        loc.updateLocalization();
        List<String> lines = new ArrayList<>();
        Telemetry telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (proxy, method, args) -> {
                    if (args != null) lines.add(Arrays.deepToString(args));
                    return null;
                });
        loc.printTelemetry(telemetry);
        assertTrue("no TICKS_PER_MM reason in " + lines,
                lines.stream().anyMatch(l -> l.contains("TICKS_PER_MM")));
    }
}
