package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.interfaces.KodiLocalization;

/**
 * Robust implementation of localization supporting Pinpoint and 2-Wheel Odometry.
 */
public class KodiLocalizationHardware implements KodiLocalization {

    private DcMotorEx verticalEncoder, horizontalEncoder;
    private KodiIMU imu;
    private GoBildaPinpointDriver pinpoint;

    private Thread updateThread;
    private volatile boolean kill = false;

    // Use a single object to store position for thread-safe snapshots
    private volatile Point currentPosition = new Point(0, 0, 0);
    
    // Internal state for 2-wheel calculations
    private double lastV = 0, lastH = 0;

    /**
     * Internal init for 2-Wheel + IMU
     */
    public void init2Wheel(HardwareMap hw, String vEnc, String hEnc, 
                          RevHubOrientationOnRobot.LogoFacingDirection logo, 
                          RevHubOrientationOnRobot.UsbFacingDirection usb) {
        verticalEncoder = hw.get(DcMotorEx.class, vEnc);
        horizontalEncoder = hw.get(DcMotorEx.class, hEnc);
        
        verticalEncoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        horizontalEncoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        verticalEncoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        horizontalEncoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        
        this.imu = new KodiIMU(hw, logo, usb);
        this.imu.reset();
    }

    /**
     * Internal init for Pinpoint
     */
    public void initPinpoint(HardwareMap hw, String name, double xOff, double yOff,
                             GoBildaPinpointDriver.EncoderDirection xDir,
                             GoBildaPinpointDriver.EncoderDirection yDir,
                             GoBildaPinpointDriver.GoBildaOdometryPods pods) {
        pinpoint = hw.get(GoBildaPinpointDriver.class, name);
        pinpoint.setOffsets(xOff, yOff, DistanceUnit.MM);
        pinpoint.setEncoderResolution(pods);
        pinpoint.setEncoderDirections(xDir, yDir);
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void updateLocalization() {
        if (pinpoint != null) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            currentPosition = new Point(
                    pose.getX(DistanceUnit.CM),
                    pose.getY(DistanceUnit.CM),
                    pose.getHeading(AngleUnit.DEGREES)
            );
        } else if (imu != null) {
            double heading = imu.getAbsoluteHeading();
            double curV = verticalEncoder.getCurrentPosition() * KodiConfig.TICKS_TO_CM_GOBILDA;
            double curH = horizontalEncoder.getCurrentPosition() * KodiConfig.TICKS_TO_CM_GOBILDA;

            double dV = curV - lastV;
            double dH = curH - lastH;
            lastV = curV;
            lastH = curH;


            double rad = Math.toRadians(360 - heading);
            double cos = Math.cos(rad);
            double sin = Math.sin(rad);

            double nx = currentPosition.x + (dH * cos - dV * sin);
            double ny = currentPosition.y + (dH * sin + dV * cos);
            
            currentPosition = new Point(nx, ny, (heading % 360 + 360) % 360);
        }
    }

    @Override
    public void startOdometry() {
        if (updateThread != null && updateThread.isAlive()) return;
        
        kill = false;
        updateThread = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted() && !kill) {
                updateLocalization();
                try {
                    Thread.sleep(10);//aprox 100hz
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
            }
        });
        updateThread.setPriority(Thread.MAX_PRIORITY);
        updateThread.start();
    }

    @Override
    public void killLocalizationThread() {
        kill = true;
        if (updateThread != null) {
            updateThread.interrupt();
        }
    }

    @Override
    public Point getLocAsPoint() {
        return currentPosition; // Atomic read of the reference
    }

    @Override
    public void printTelemetry(Telemetry telemetry) {
        Point p = currentPosition;
        telemetry.addData("Status", pinpoint != null ? "Pinpoint Active" : (imu != null ? "2-Wheel Active" : "Inactive"));
        telemetry.addData("X (cm)", "%.2f", p.x);
        telemetry.addData("Y (cm)", "%.2f", p.y);
        telemetry.addData("Heading", "%.2f°", p.theta);
    }
}
