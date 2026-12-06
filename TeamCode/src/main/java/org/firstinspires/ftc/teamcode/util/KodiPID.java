package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.math.MathUtil;
import org.firstinspires.ftc.teamcode.math.PursuitMath;

import java.util.function.DoubleSupplier;

/**
 * One-axis motion profiler used by the pursuit: an acceleration ramp times an arctan braking curve, with
 * {@code speed = clamp(accel * secondsSinceStart, 0, maxV)} and
 * {@code out = clamp(atan(filteredError * (pi/2 / brakeDist)) * speed, -maxV, maxV)}. Far from the target the output
 * is the (ramping) max speed; inside {@code brakeDist} it falls off smoothly to zero. Error and {@code brakeDist} share
 * a unit (mm for X/Y, degrees for rotation). The error goes through an EMA filter, every input is sanitised (the brake
 * distance and acceleration have minimums, non-finite errors count as 0) so a bad Dashboard value such as
 * {@code brakeDist = 0} can never produce NaN, and {@code reset} restarts the ramp and the filter. The clock is
 * injectable for tests.
 */
public class KodiPID {
    public static final double MIN_BRAKE_DIST = 1e-3;
    public static final double MIN_ACCEL = 1e-3;

    private final DoubleSupplier clock;

    private double kA;
    private double kV;
    private double kTan;

    private double startTime;
    private double filteredError = 0;
    private final double alpha = 0.8;

    public static double systemSeconds() {
        return System.nanoTime() * 1e-9;
    }

    public KodiPID(double accel, double maxV, double brakeDist) {
        this(accel, maxV, brakeDist, KodiPID::systemSeconds);
    }

    public KodiPID(double accel, double maxV, double brakeDist, DoubleSupplier clock) {
        this.clock = clock;
        updateCoef(accel, maxV, brakeDist);
        startTime = clock.getAsDouble();
    }

    public void updateCoef(double accel, double maxV, double brakeDist) {
        kA = Math.max(MIN_ACCEL, PursuitMath.finiteOr(accel, MIN_ACCEL));
        kV = MathUtil.clamp(PursuitMath.finiteOr(maxV, 0.0), 0.0, 1.0);
        double br = Math.max(MIN_BRAKE_DIST, PursuitMath.finiteOr(brakeDist, MIN_BRAKE_DIST));
        kTan = Math.PI * 0.5 / br;
    }

    public double getSpeed2(double error) {
        double e = PursuitMath.finiteOr(error, 0.0);
        filteredError = alpha * e + (1 - alpha) * filteredError;

        double speed = MathUtil.clamp(kA * (clock.getAsDouble() - startTime), 0, kV);
        return MathUtil.clamp(Math.atan(filteredError * kTan) * speed, -kV, kV);
    }

    public void resetSpeed() {
        startTime = clock.getAsDouble();
        filteredError = 0;
    }
}
