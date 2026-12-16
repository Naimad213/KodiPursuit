package org.firstinspires.ftc.teamcode.kodi.wrappers;

import org.firstinspires.ftc.teamcode.kodi.interfaces.KodiDrive;
import org.firstinspires.ftc.teamcode.kodi.math.PursuitMath;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiConfigException;
import org.firstinspires.ftc.teamcode.kodi.utils.KodiHardware;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;


import java.util.ArrayList;
import java.util.List;

/**
 * Standard mecanum drivetrain with the convention x = strafe right, y = forward, r = rotation (positive = clockwise).
 * Motor writes go through {@link CachedMotor}, so identical powers are not re-sent to the hub and battery droop is
 * compensated by the {@link PowerBudgeter} (share one with {@code withBudgeter} before {@code init}). Motors are ordered
 * FL, FR, BL, BR. {@code init} throws a {@link KodiConfigException} listing every missing motor; the overload with an
 * error list appends them instead.
 */
public class KodiMecanumDrive implements KodiDrive {
    private CachedMotor frontLeft, frontRight, backLeft, backRight;
    private CachedMotor[] motors = new CachedMotor[4];
    private PowerBudgeter budgeter = new PowerBudgeter();
    private final double[] mix = new double[4];
    private final double[] rot = new double[2];
    private long lastFlushNs = 0;

    public KodiMecanumDrive withBudgeter(PowerBudgeter budgeter) {
        if (budgeter != null) this.budgeter = budgeter;
        return this;
    }

    @Override
    public void init(HardwareMap hw, String fl, String fr, String bl, String br,
                     boolean flRev, boolean frRev, boolean blRev, boolean brRev) {
        List<String> errors = new ArrayList<>();
        init(hw, fl, fr, bl, br, flRev, frRev, blRev, brRev, errors);
        if (!errors.isEmpty()) throw new KodiConfigException(errors);
    }

    public void init(HardwareMap hw, String fl, String fr, String bl, String br,
                     boolean flRev, boolean frRev, boolean blRev, boolean brRev,
                     List<String> errors) {
        DcMotorEx mFL = KodiHardware.safeGet(hw, DcMotorEx.class, fl, "front-left motor", errors);
        DcMotorEx mFR = KodiHardware.safeGet(hw, DcMotorEx.class, fr, "front-right motor", errors);
        DcMotorEx mBL = KodiHardware.safeGet(hw, DcMotorEx.class, bl, "back-left motor", errors);
        DcMotorEx mBR = KodiHardware.safeGet(hw, DcMotorEx.class, br, "back-right motor", errors);
        if (mFL == null || mFR == null || mBL == null || mBR == null) return;

        frontLeft = wrap(mFL, flRev);
        frontRight = wrap(mFR, frRev);
        backLeft = wrap(mBL, blRev);
        backRight = wrap(mBR, brRev);
        motors = new CachedMotor[]{frontLeft, frontRight, backLeft, backRight};
    }

    private CachedMotor wrap(DcMotorEx m, boolean reversed) {
        CachedMotor c = new CachedMotor(m, PowerBudgeter.PriorityTier.DRIVETRAIN, budgeter);
        c.configure(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD,
                null, DcMotor.ZeroPowerBehavior.BRAKE);
        return c;
    }

    public boolean isReady() {
        return frontLeft != null;
    }

    @Override
    public synchronized void driveRobotCentric(double x, double y, double r) {
        if (!isReady()) return;
        PursuitMath.mecanumMix(PursuitMath.finiteOr(x, 0.0), PursuitMath.finiteOr(y, 0.0), PursuitMath.finiteOr(r, 0.0), mix);
        frontLeft.setTargetPower(mix[0]);
        backLeft.setTargetPower(mix[1]);
        frontRight.setTargetPower(mix[2]);
        backRight.setTargetPower(mix[3]);
        flush();
    }

    @Override
    public synchronized void driveFieldCentric(double x, double y, double r, double heading) {
        PursuitMath.fieldToRobot(PursuitMath.finiteOr(x, 0.0), PursuitMath.finiteOr(y, 0.0), PursuitMath.finiteOr(heading, 0.0), rot);
        driveRobotCentric(rot[0], rot[1], r);
    }

    @Override
    public synchronized void stop() {
        if (!isReady()) return;
        frontLeft.setTargetPower(0);
        backLeft.setTargetPower(0);
        frontRight.setTargetPower(0);
        backRight.setTargetPower(0);
        flush();
    }

    private void flush() {
        long now = System.nanoTime();
        double dt = lastFlushNs == 0 ? 0.0 : (now - lastFlushNs) * 1e-9;
        lastFlushNs = now;
        frontLeft.flush(dt);
        backLeft.flush(dt);
        frontRight.flush(dt);
        backRight.flush(dt);
    }

    public CachedMotor[] getMotors() {
        return motors;
    }
}
