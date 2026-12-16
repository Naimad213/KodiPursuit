package org.firstinspires.ftc.teamcode.kodi.wrappers;

import android.app.Activity;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.concurrent.atomic.AtomicReference;

/**
 * A safety net that asks the FTC SDK to tell the robot when the OpMode ends, whatever the reason: the Stop button on
 * the Driver Station, a lost connection, or an exception that skipped the {@code shutdown()} call. It then runs the
 * robot's quiet shutdown (stop the path, zero every motor, stop the odometry timer, give hub caching back to the SDK),
 * so a timer left running can never keep driving or polling dead hardware. {@code attach} returns null (and does
 * nothing) when there is no Android activity behind the hardware map, as in a unit test; {@code detach} removes the
 * listener and is safe to call twice.
 */
public final class OpModeGuard implements OpModeManagerNotifier.Notifications {
    private final Runnable quietShutdown;
    private final AtomicReference<OpModeManagerImpl> manager = new AtomicReference<>();

    private OpModeGuard(Runnable quietShutdown) {
        this.quietShutdown = quietShutdown;
    }

    static OpModeGuard attach(HardwareMap hardwareMap, Runnable quietShutdown) {
        try {
            if (hardwareMap == null || !(hardwareMap.appContext instanceof Activity)) return null;
            OpModeManagerImpl m = OpModeManagerImpl.getOpModeManagerOfActivity((Activity) hardwareMap.appContext);
            if (m == null) return null;
            OpModeGuard guard = new OpModeGuard(quietShutdown);
            guard.manager.set(m);
            m.registerListener(guard);
            return guard;
        } catch (Throwable t) {
            return null;
        }
    }

    void detach() {
        OpModeManagerImpl m = manager.getAndSet(null);
        if (m == null) return;
        try {
            m.unregisterListener(this);
        } catch (Throwable ignored) {
        }
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
        quietShutdown.run();
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
        quietShutdown.run();
    }
}
