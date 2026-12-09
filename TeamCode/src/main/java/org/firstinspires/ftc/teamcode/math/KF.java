package org.firstinspires.ftc.teamcode.math;

public class KF {
    private double Q; // Process Noise (How fast the real world moves away from our model)
    private double R; // Measurement Noise (How much we distrust the sensor/math)
    private double P = 1.0; // Error Covariance
    private double x; // Estimated value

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
        // Prediction update
        P = P + Q;

        // Measurement update (Kalman Gain)
        double K = P / (P + R);
        x = x + K * (measurement - x);
        P = (1 - K) * P;

        return x;
    }
}
