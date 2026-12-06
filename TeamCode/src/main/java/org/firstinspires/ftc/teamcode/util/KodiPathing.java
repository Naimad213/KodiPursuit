package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.interfaces.KodiLocalization;
import org.firstinspires.ftc.teamcode.interfaces.KodiPursuit;
import org.firstinspires.ftc.teamcode.math.PursuitMath;

import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.List;

/**
 * Pure Pursuit path follower. The maths lives in {@link PursuitController}; this class queues waypoints and runs the
 * controller on a background "KodiPursuit" thread at about 100 Hz. Units: millimetres and degrees. Waypoints with a
 * non-finite x or y are skipped (counted in {@code getRejectedWaypoints}); the queue is always consumed by
 * {@code execute} or {@code asCommand}, so a late call cannot leak into the next path, and only one path runs at a time.
 * The thread waits for the first real pose before starting, re-reads {@link KodiConfig} every loop so Dashboard edits
 * apply live, stops the motors if localization becomes unhealthy, and on any unexpected failure leaves the robot stopped
 * and keeps the message in {@code getLastError}.
 */
public class KodiPathing implements KodiPursuit {
    private static final long LOCALIZATION_WAIT_MS = 2000;
    private static final long LOOP_SLEEP_MS = 10;

    private final KodiLocalization loc;
    private final KodiDrive drive;
    private final Telemetry telemetry;

    private final PursuitController controller = new PursuitController();
    private final PursuitParams params = new PursuitParams();
    private final Object lock = new Object();
    private final List<Point> queue = new ArrayList<>();

    private Thread pursuitThread;
    private volatile boolean kill = false;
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
        if (pursuitThread != null && pursuitThread.isAlive()) return this;
        startPath(path);
        return this;
    }

    private void startPath(List<Point> path) {
        kill = false;
        t_index = -1;
        lastError = "";
        controller.reset();
        pursuitThread = new Thread(() -> runPath(path), "KodiPursuit");
        pursuitThread.setPriority(Thread.MAX_PRIORITY);
        pursuitThread.start();
    }

    @Override
    public Command asCommand() {
        final List<Point> path = takeQueue();
        return new Command() {
            @Override
            public void start() {
                if (!finished()) kill();
                startPath(path);
            }

            @Override
            public boolean run(double dt) {
                return finished();
            }

            @Override
            public void cancel() {
                kill();
            }
        };
    }

    @Override
    public int waypointIndex() {
        return t_index;
    }

    private void runPath(List<Point> path) {
        try {
            long deadline = System.currentTimeMillis() + LOCALIZATION_WAIT_MS;
            while (!kill && !loc.isReady() && System.currentTimeMillis() < deadline) {
                Thread.sleep(5);
            }
            if (kill) return;

            KodiConfig.fill(params);
            controller.start(path, loc.isReady() ? loc.getLocAsPoint() : null, params);

            while (!kill && controller.isRunning()) {
                if (!loc.isHealthy()) {
                    controller.abort(PursuitController.Status.LOCALIZATION_LOST);
                    break;
                }
                KodiConfig.fill(params);
                PursuitController.Output o = controller.update(loc.getLocAsPoint(), params);
                if (kill) break;
                drive.driveFieldCentric(o.x, o.y, o.r, o.heading);

                t_errX = o.errX; t_errY = o.errY; t_errTheta = o.errTheta; t_dist = o.dist;
                t_outX = o.x; t_outY = o.y; t_outR = o.r; t_index = o.index;

                Thread.sleep(LOOP_SLEEP_MS);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (RuntimeException e) {
            lastError = e.getClass().getSimpleName() + ": " + e.getMessage();
            controller.abort(PursuitController.Status.KILLED);
        } finally {
            if (kill) controller.abort(PursuitController.Status.KILLED);
            drive.stop();
        }
    }

    @Override
    public void printTelemetry() {
        telemetry.addData("Pathing", controller.status());
        if (controller.status() == PursuitController.Status.NOT_TUNED) {
            telemetry.addData("NOT TUNED", "set " + controller.notTunedReason()
                    + " above 0 in FTC Dashboard (KodiConfig) or run the tuner");
        }
        if (!lastError.isEmpty()) telemetry.addData("Path error", lastError);
        if (rejectedWaypoints.get() > 0) telemetry.addData("Ignored waypoints (NaN)", rejectedWaypoints.get());
        telemetry.addData("Waypoint", t_index);
        telemetry.addData("Dist to Target", "%.1f mm", t_dist);
        telemetry.addData("Error X/Y/T", "%.1f / %.1f / %.1f", t_errX, t_errY, t_errTheta);
        telemetry.addData("Power X/Y/R", "%.2f / %.2f / %.2f", t_outX, t_outY, t_outR);
    }

    @Override
    public boolean finished() {
        return pursuitThread == null || !pursuitThread.isAlive();
    }

    @Override
    public PursuitController.Status status() {
        return controller.status();
    }

    @Override
    public void kill() {
        kill = true;
        controller.abort(PursuitController.Status.KILLED);
        Thread t = pursuitThread;
        if (t != null) {
            t.interrupt();
            try {
                t.join(100);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
        drive.stop();
    }

    @Override
    public void shutdown() {
        kill();
        loc.killLocalizationThread();
    }
}
