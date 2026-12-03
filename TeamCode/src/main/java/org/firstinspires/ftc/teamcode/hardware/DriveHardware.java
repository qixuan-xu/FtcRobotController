package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

/**
 * FTC mecanum drivetrain hardware containing the four drive motors.
 *
 * <p>The default Robot Controller configuration names are FL, FR, RL and RR.
 * Left motors are reversed so that positive power drives every wheel forward.
 */
public class DriveHardware {
    public static final String DEFAULT_FL_NAME = "FL";
    public static final String DEFAULT_FR_NAME = "FR";
    public static final String DEFAULT_RL_NAME = "RL";
    public static final String DEFAULT_RR_NAME = "RR";

    public final DcMotor frontLeft;
    public final DcMotor frontRight;
    public final DcMotor rearLeft;
    public final DcMotor rearRight;

    // Short aliases matching the Robot Controller configuration names.
    public final DcMotor FL;
    public final DcMotor FR;
    public final DcMotor RL;
    public final DcMotor RR;

    private boolean directionsInitialized;
    private boolean lastFlReversed;
    private boolean lastFrReversed;
    private boolean lastRlReversed;
    private boolean lastRrReversed;

    public DriveHardware(HardwareMap hardwareMap) {
        this(hardwareMap, Constants.FL_NAME, Constants.FR_NAME,
                Constants.RL_NAME, Constants.RR_NAME);
    }

    public DriveHardware(HardwareMap hardwareMap, String flName, String frName,
                         String rlName, String rrName) {
        frontLeft = hardwareMap.get(DcMotor.class, flName);
        frontRight = hardwareMap.get(DcMotor.class, frName);
        rearLeft = hardwareMap.get(DcMotor.class, rlName);
        rearRight = hardwareMap.get(DcMotor.class, rrName);

        FL = frontLeft;
        FR = frontRight;
        RL = rearLeft;
        RR = rearRight;

        applyConfiguration();

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stop();
    }

    /** Applies powers in FL, FR, RL, RR order. */
    public void setPowers(double frontLeftPower, double frontRightPower,
                          double rearLeftPower, double rearRightPower) {
        applyConfiguration();
        frontLeft.setPower(clipPower(frontLeftPower));
        frontRight.setPower(clipPower(frontRightPower));
        rearLeft.setPower(clipPower(rearLeftPower));
        rearRight.setPower(clipPower(rearRightPower));
    }

    /** Applies an array returned by {@link DriveMath#mecanum(double, double, double)}. */
    public void setPowers(double[] powers) {
        if (powers == null || powers.length != 4) {
            throw new IllegalArgumentException("powers must contain FL, FR, RL and RR");
        }
        setPowers(powers[0], powers[1], powers[2], powers[3]);
    }

    public void stop() {
        setPowers(0.0, 0.0, 0.0, 0.0);
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        frontLeft.setZeroPowerBehavior(behavior);
        frontRight.setZeroPowerBehavior(behavior);
        rearLeft.setZeroPowerBehavior(behavior);
        rearRight.setZeroPowerBehavior(behavior);
    }

    public void setRunMode(DcMotor.RunMode mode) {
        frontLeft.setMode(mode);
        frontRight.setMode(mode);
        rearLeft.setMode(mode);
        rearRight.setMode(mode);
    }

    /** Applies live motor-direction values from the Dashboard Constants page. */
    public void applyConfiguration() {
        if (!directionsInitialized || lastFlReversed != Constants.FL_REVERSED) {
            frontLeft.setDirection(direction(Constants.FL_REVERSED));
            lastFlReversed = Constants.FL_REVERSED;
        }
        if (!directionsInitialized || lastFrReversed != Constants.FR_REVERSED) {
            frontRight.setDirection(direction(Constants.FR_REVERSED));
            lastFrReversed = Constants.FR_REVERSED;
        }
        if (!directionsInitialized || lastRlReversed != Constants.RL_REVERSED) {
            rearLeft.setDirection(direction(Constants.RL_REVERSED));
            lastRlReversed = Constants.RL_REVERSED;
        }
        if (!directionsInitialized || lastRrReversed != Constants.RR_REVERSED) {
            rearRight.setDirection(direction(Constants.RR_REVERSED));
            lastRrReversed = Constants.RR_REVERSED;
        }
        directionsInitialized = true;
    }

    private static DcMotorSimple.Direction direction(boolean reversed) {
        return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    private static double clipPower(double power) {
        return Math.max(-1.0, Math.min(1.0, power));
    }
}
