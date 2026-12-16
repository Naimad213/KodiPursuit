package org.firstinspires.ftc.teamcode.kodi.math;

public class KF {
    private double Q;
    private double R;
    private double P = 1.0;
    private double x;

    public KF(double Q, double R, double initialValue) {
        setNoise(Q, R);
        this.x = PursuitMath.finiteOr(initialValue, 0.0);
    }

    public void setNoise(double Q, double R) {
        this.Q = Math.max(0.0, PursuitMath.finiteOr(Q, 0.0));
        this.R = Math.max(0.0, PursuitMath.finiteOr(R, 0.0));
    }

    public void reset(double value) {
        this.x = PursuitMath.finiteOr(value, 0.0);
        this.P = 1.0;
    }

    public double update(double measurement) {
        if (!Double.isFinite(measurement)) return x;
        P = P + Q;

        double denom = P + R;
        if (denom <= 0.0) {
            x = measurement;
            P = 0.0;
            return x;
        }
        double K = P / denom;
        x = x + K * (measurement - x);
        P = (1 - K) * P;

        return x;
    }
}
