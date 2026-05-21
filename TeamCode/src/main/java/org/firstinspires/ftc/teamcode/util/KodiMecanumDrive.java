package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.interfaces.KodiDrive;

/**
 * Standard Mecanum Drivetrain implementation.
 */
public class KodiMecanumDrive implements KodiDrive {

    private DcMotor frontLeft, frontRight, backLeft, backRight;

    /**
     * Initializes the motors. This is called by the Builder.
     */

    @Override
    public void init(HardwareMap hw,
                     String fl,
                     String fr,
                     String bl,
                     String br,
                     boolean flRev,
                     boolean frRev,
                     boolean blRev,
                     boolean brRev) {
        frontLeft = hw.get(DcMotor.class, fl);
        frontRight = hw.get(DcMotor.class, fr);
        backLeft = hw.get(DcMotor.class, bl);
        backRight = hw.get(DcMotor.class, br);

        frontLeft.setDirection(flRev ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(frRev ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(blRev ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(brRev ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

      
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void driveRobotCentric(double x, double y, double r) {
        double lF = y + x + r;
        double lR = y - x + r;
        double rF = y - x - r;
        double rR = y + x - r;

        double denom = Math.max(1.0, Math.max(Math.abs(lF), Math.max(Math.abs(lR), Math.max(Math.abs(rF), Math.abs(rR)))));

        frontLeft.setPower(lF / denom);
        backLeft.setPower(lR / denom);
        frontRight.setPower(rF / denom);
        backRight.setPower(rR / denom);
    }

    @Override
    public void driveFieldCentric(double x, double y, double r, double heading) {
        double headingRad = Math.toRadians(-heading);
        double rotX = x * Math.cos(headingRad) - y * Math.sin(headingRad);
        double rotY = x * Math.sin(headingRad) + y * Math.cos(headingRad);
        driveRobotCentric(rotX, rotY, r);
    }
}
