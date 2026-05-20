package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.interfaces.KodiLocalization;

public class KodiIMULocalization implements KodiLocalization {

    public DcMotorEx verticalEncoder, horizontalEncoder;
    public KodiIMU imu;
    private Thread updateThread;


    public  double x = 0, y = 0, theta = 0;
    private volatile boolean kill = false;

    public KodiIMULocalization(HardwareMap hw,
                               String encoderNameV,
                               String encoderNameH,
                               RevHubOrientationOnRobot.LogoFacingDirection logoFacing,
                               RevHubOrientationOnRobot.UsbFacingDirection usbFacing) {
        verticalEncoder =  hw.get(DcMotorEx.class, encoderNameV);
        horizontalEncoder = hw.get(DcMotorEx.class, encoderNameH);
        verticalEncoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        horizontalEncoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        verticalEncoder.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        horizontalEncoder.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        this.imu = new KodiIMU(hw, logoFacing, usbFacing);//by-default numele la imu = "imu"
    }

    @Override
    public void startOdometry() {
        kill = false;
        updateThread = new Thread(() -> {
            imu.reset();
            imu.invertGyro();
            double prevV = 0, prevH = 0;

            while (!Thread.currentThread().isInterrupted() && !kill) {

                theta = imu.getAbsoluteHeading();
                theta = (theta % 360 + 360) % 360;


                double currentV = verticalEncoder.getCurrentPosition() * KodiConfig.TICKS_TO_CM_GOBILDA;
                double currentH = horizontalEncoder.getCurrentPosition() * KodiConfig.TICKS_TO_CM_GOBILDA;

                double dV = currentV - prevV;
                double dH = currentH - prevH;

                prevV = currentV;
                prevH = currentH;

                double radTheta = Math.toRadians(360 - theta);
                double cos = Math.cos(radTheta);
                double sin = Math.sin(radTheta);

                x += dH * cos - dV * sin;
                y += dH * sin + dV * cos;
            }
        });
        updateThread.start();
    }

    @Override
    public void killThread() {
        kill = true;
        if(updateThread != null) {
            updateThread.interrupt();
        }
    }

    @Override
    public Point getLocAsPoint() {
        return new Point(x, y, theta);
    }
}