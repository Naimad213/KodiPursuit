package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.interfaces.KodiDrive;

public class KodiMecanumDrive implements KodiDrive {


        private final DcMotor frontLeft, frontRight, backLeft, backRight;

        public KodiMecanumDrive(HardwareMap hw, String fl, String fr, String bl, String br) {
            frontLeft = hw.get(DcMotor.class, fl);
            frontRight = hw.get(DcMotor.class, fr);
            backLeft = hw.get(DcMotor.class, bl);
            backRight = hw.get(DcMotor.class, br);
        }

        @Override
        public void driveRobotCentric(double x, double y, double r) {

            double lF = y + x + r;
            double lR = y - x + r;
            double rF = y - x - r;
            double rR = y + x - r;

            double denom = Math.max(
                    1,
                    Math.max(
                            Math.max(
                                    Math.abs(lF),Math.abs(lR)
                            ),
                            Math.max(
                                    Math.abs(rF),Math.abs(rR)
                            )
                    )
            );

            lF /= denom;
            lR /= denom;
            rF /= denom;
            rR /= denom;

            frontLeft.setPower(lF);
            backLeft.setPower(lR);
            frontRight.setPower(rF);
            backRight.setPower(rR);
        }

        @Override
        public void driveFieldCentric(double x, double y, double r, double heading) {

            double headingRad = Math.toRadians(heading);
            
            double rotX = x * Math.cos(-headingRad) - y * Math.sin(-headingRad);
            double rotY = x * Math.sin(-headingRad) + y * Math.cos(-headingRad);


            driveRobotCentric(rotX, rotY, r);
        }

}
