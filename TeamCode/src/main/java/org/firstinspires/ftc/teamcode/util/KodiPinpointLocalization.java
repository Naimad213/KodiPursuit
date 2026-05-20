package org.firstinspires.ftc.teamcode.util;



import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.interfaces.KodiLocalization;

@com.acmerobotics.dashboard.config.Config
public class KodiPinpointLocalization implements KodiLocalization {

    public GoBildaPinpointDriver pinpoint;
    Thread updateThread;

    Pose2D pose;


    /// volatile pentru valori fresh

    public volatile double x = 0, y = 0, theta = 0;
    private volatile boolean kill = false;

    public KodiPinpointLocalization(HardwareMap hardwareMap,
                                    String pinpointName,
                                    double xOffsetMM,
                                    double yOffsetMM,
                                    GoBildaPinpointDriver.EncoderDirection xEncoderDirection,
                                    GoBildaPinpointDriver.EncoderDirection yEncoderDirection,
                                    GoBildaPinpointDriver.GoBildaOdometryPods podType) {

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, pinpointName);
        pinpoint.setOffsets(xOffsetMM, yOffsetMM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(podType);
        pinpoint.setEncoderDirections(xEncoderDirection, yEncoderDirection);
        pinpoint.resetPosAndIMU();
    }
    @Override
    public void startOdometry() {
        kill = false;
        updateThread = new Thread(() -> {
            while (!Thread.currentThread().isInterrupted() && !kill) {
                pinpoint.update();
                pose = pinpoint.getPosition();
                x = pose.getX(DistanceUnit.CM);
                y = pose.getY(DistanceUnit.CM);
                theta = pose.getHeading(AngleUnit.DEGREES);
            }
        });
        updateThread.setPriority(Thread.NORM_PRIORITY + 1);
        updateThread.start();
    }




    @Override
    public void killThread() {
        // Oprim bucla while
        kill = true;
        if (updateThread != null) {
            updateThread.interrupt();
        }
    }

    @Override
    public Point getLocAsPoint() {
        return new Point(x,y,theta);
    }


}