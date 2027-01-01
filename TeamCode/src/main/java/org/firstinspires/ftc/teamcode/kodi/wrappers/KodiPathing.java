package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.kodi.math.PursuitController;
import org.firstinspires.ftc.teamcode.kodi.math.PursuitMath;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfig;
import org.firstinspires.ftc.teamcode.kodi.utils.PathStatus;
import org.firstinspires.ftc.teamcode.kodi.utils.Point;
import org.firstinspires.ftc.teamcode.kodi.utils.PursuitParams;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ScheduledFuture;
import java.util.concurrent.ScheduledThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;

/*
 * MOD LOG
 * - 2026-12-28 | 30f90b0 | test | snap/printTelemetry (L218-L235): snap tiny error and power telemetry to 0.0, stop -0.0 prints.
 * - 2026-12-29 | pre-release | pre-release | Javadoc: use path controller naming.
 * - 2027-01-01 | bughunt-fixes | test | PathRun/finish/kill: old run quit if not current, cancel only self.
 * - 2027-01-01 | pre-release | pre-release | PathRun.finish/kill (L212, L222, L278): guard null future before cancel(false).
 */

/**
 * Pure Pursuit path controller. The maths lives in {@link PursuitController}; this class queues waypoints and runs the
 * controller from a timer (a single-thread scheduled executor named "KodiPursuit", one step every 10 ms, no sleeping
 * anywhere). Units: millimetres and degrees. Waypoints with a
 * non-finite x or y are skipped (counted in {@code getRejectedWaypoints}); the queue is always consumed by
 * {@code execute}, so a late call cannot leak into the next path, and only one path runs at a time.
 * The first timer steps wait for the first real pose (up to 2 s) before the path starts, re-reads {@link KodiConfig} every loop so KodiVisualizer edits
 * apply live, stops the motors if localization becomes unhealthy, and on any unexpected failure leaves the robot stopped
 * and keeps the message in {@code getLastError}. {@code busy()} is true while a path runs and {@code nearTarget(r)} is true
 * once the predicted stop point is within r mm of the path's last waypoint.
 */
public class KodiPathing extends KodiPursuit {
    private static final long LOCALIZATION_WAIT_MS = 2000;
    private static final long LOOP_PERIOD_MS = 10;

    private final KodiLocalization loc;
    private final KodiDrive drive;
    private final Telemetry telemetry;

    private final PursuitController controller = new PursuitController();
    private final PursuitParams params = new PursuitParams();
    private final Object lock = new Object();
    private final List<Point> queue = new ArrayList<>();

    private volatile ScheduledThreadPoolExecutor executor;
    private PathRun current;
    private final Object runLock = new Object();
    private volatile boolean running = false;
    private volatile boolean kill = false;
    private volatile boolean lockedOut = false;
    private final AtomicInteger rejectedWaypoints = new AtomicInteger();
    private volatile String lastError = "";

    private volatile double t_errX, t_errY, t_errTheta, t_dist;
    private volatile double t_outX, t_outY, t_outR;
    private volatile int t_index = -1;

    public KodiPathing(KodiDrive drive, Telemetry telemetry, KodiLocalization loc) {
        this.drive = drive;
        this.telemetry = telemetry;
        this.loc = loc;
    }

    @Override
    public KodiPursuit goTo(double x, double y) {
        return add(new Point(x, y, Double.NaN));
    }

    @Override
    public KodiPursuit goTo(double x, double y, double theta) {
        return add(new Point(x, y, PursuitMath.finiteOr(theta, Double.NaN)));
    }

    private KodiPursuit add(Point p) {
        if (!p.hasFinitePosition()) {
            rejectedWaypoints.incrementAndGet();
            return this;
        }
        synchronized (lock) {
            queue.add(p);
        }
        return this;
    }

    public int getRejectedWaypoints() {
        return rejectedWaypoints.get();
    }

    public String getLastError() {
        return lastError;
    }

    List<Point> takeQueue() {
        synchronized (lock) {
            List<Point> copy = new ArrayList<>(queue);
            queue.clear();
            return copy;
        }
    }

    @Override
    public KodiPursuit execute() {
        List<Point> path = takeQueue();
        synchronized (runLock) {
            if (lockedOut || running) return this;
            startPath(path);
        }
        return this;
    }

    @Override
    public void lockout() {
        lockedOut = true;
        kill();
    }

    private ScheduledThreadPoolExecutor executor() {
        if (executor == null || executor.isShutdown()) {
            executor = new ScheduledThreadPoolExecutor(1, r -> {
                Thread t = new Thread(r, "KodiPursuit");
                t.setDaemon(true);
                t.setPriority(Thread.MAX_PRIORITY);
                return t;
            });
            executor.setRemoveOnCancelPolicy(true);
            executor.setKeepAliveTime(1, TimeUnit.SECONDS);
            executor.allowCoreThreadTimeOut(true);
        }
        return executor;
    }

    private void startPath(List<Point> path) {
        synchronized (runLock) {
            kill = false;
            t_index = -1;
            lastError = "";
            controller.reset();
            running = true;
            PathRun run = new PathRun(path);
            current = run;
            run.future = executor().scheduleWithFixedDelay(run, 0, LOOP_PERIOD_MS, TimeUnit.MILLISECONDS);
        }
    }

    @Override
    public int waypointIndex() {
        return t_index;
    }

    private final class PathRun implements Runnable {
        private final List<Point> path;
        private final long deadlineNs = System.nanoTime() + LOCALIZATION_WAIT_MS * 1_000_000L;
        private boolean started = false;
        private ScheduledFuture<?> future;

        PathRun(List<Point> path) {
            this.path = path;
        }

        @Override
        public void run() {
            synchronized (runLock) {
                if (!running || current != this) return;
                try {
                    if (kill) {
                        finish();
                        return;
                    }
                    if (!started) {
                        if (!loc.isReady() && System.nanoTime() < deadlineNs) return;
                        KodiConfig.fill(params);
                        controller.start(path, loc.isReady() ? loc.getLocAsPoint() : null, params);
                        started = true;
                    }
                    if (!controller.isRunning()) {
                        finish();
                        return;
                    }
                    if (!loc.isHealthy()) {
                        controller.abort(PathStatus.LOCALIZATION_LOST);
                        finish();
                        return;
                    }
                    KodiConfig.fill(params);
                    PursuitController.Output o = controller.update(loc.getLocAsPoint(), params);
                    if (kill) {
                        finish();
                        return;
                    }
                    drive.driveFieldCentric(o.x, o.y, o.r, o.heading);

                    t_errX = o.errX; t_errY = o.errY; t_errTheta = o.errTheta; t_dist = o.dist;
                    t_outX = o.x; t_outY = o.y; t_outR = o.r; t_index = o.index;
                    if (!controller.isRunning()) finish();
                } catch (Throwable e) {
                    lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
                    controller.abort(PathStatus.KILLED);
                    finish();
                }
            }
        }

        private void finish() {
            if (current != this) {
                if (future != null) future.cancel(false);
                return;
            }
            try {
                if (kill) controller.abort(PathStatus.KILLED);
                drive.stop();
            } catch (Throwable e) {
                lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
            } finally {
                running = false;
                if (future != null) future.cancel(false);
            }
        }
    }

    private static double snap(double v, int decimals) {
        return Math.abs(v) < 0.5 * Math.pow(10, -decimals) ? 0.0 : v;
    }

    @Override
    public void printTelemetry() {
        telemetry.addData("Pathing", controller.status());
        if (controller.status() == PathStatus.NOT_TUNED) {
            telemetry.addData("NOT TUNED", "set " + controller.notTunedReason()
                    + " above 0 in KodiVisualizer (KodiConfig) or run the tuner");
        }
        if (!lastError.isEmpty()) telemetry.addData("Path error", lastError);
        if (rejectedWaypoints.get() > 0) telemetry.addData("Ignored waypoints (NaN)", rejectedWaypoints.get());
        telemetry.addData("Waypoint", t_index);
        telemetry.addData("Dist to Target", "%.1f mm", t_dist);
        telemetry.addData("Error X/Y/T", "%.1f / %.1f / %.1f", snap(t_errX, 1), snap(t_errY, 1), snap(t_errTheta, 1));
        telemetry.addData("Power X/Y/R", "%.2f / %.2f / %.2f", snap(t_outX, 2), snap(t_outY, 2), snap(t_outR, 2));
    }

    @Override
    public boolean finished() {
        return !running;
    }

    @Override
    public boolean busy() {
        return running;
    }

    @Override
    public boolean nearTarget(double radiusMm) {
        double d = controller.distanceToFinal(loc.getPredictedPose());
        return d < radiusMm;
    }

    @Override
    public PathStatus status() {
        return controller.status();
    }

    @Override
    public void kill() {
        kill = true;
        synchronized (runLock) {
            controller.abort(PathStatus.KILLED);
            try {
                drive.stop();
            } catch (Throwable e) {
                lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
            } finally {
                running = false;
                if (current != null && current.future != null) current.future.cancel(false);
            }
        }
    }

    @Override
    public void shutdown() {
        lockedOut = true;
        kill();
        ScheduledThreadPoolExecutor ex = executor;
        if (ex != null) ex.shutdownNow();
        loc.killLocalizationThread();
    }
}
