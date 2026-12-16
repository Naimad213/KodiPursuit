package org.firstinspires.ftc.teamcode.kodi.math;

public class KF {
    private double Q;
    private double R;
    private double P = 1.0;
    private double x;

    public KF(double Q, double R, double initialValue) {
        this.Q = Q;
        this.R = R;
        this.x = initialValue;
    }

    public void setNoise(double Q, double R) {
        this.Q = Q;
        this.R = R;
    }

    public void reset(double value) {
        this.x = value;
        this.P = 1.0;
    }

    public double update(double measurement) {
        P = P + Q;

        double K = P / (P + R);
        x = x + K * (measurement - x);
        P = (1 - K) * P;

        return x;
    }
}
