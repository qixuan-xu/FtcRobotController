package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Odometry combining REV Hub yaw with translation from pods or drive encoders.
 *
 * <p>Coordinates are in inches, with +X forward and +Y right at zero heading.
 * Heading is in radians, counterclockwise-positive.
 */
public class Odometry {
    private final Supplier<Translation> readTranslation;
    private final DoubleSupplier imuHeadingRadians;
    private final boolean driveEncoders;

    private double currentX;
    private double currentY;
    private double currentHeading;

    private double previousForwardInches;
    private double previousStrafeInches;
    private double previousImuHeading;

    public Odometry(HardwareMap hardwareMap) {
        this(
                makePodEncoder(hardwareMap.get(DcMotor.class, Constants.ODO_FORWARD_NAME),
                        Constants.ODO_FORWARD_REVERSED),
                makePodEncoder(hardwareMap.get(DcMotor.class, Constants.ODO_STRAFE_NAME),
                        Constants.ODO_STRAFE_REVERSED),
                new RobotIMU(hardwareMap)::getHeadingRadians);
    }

    /** Builds odometry from explicit pods and a CCW-positive yaw source in radians. */
    public Odometry(Encoder forwardWheel, Encoder strafeWheel, DoubleSupplier imuHeadingRadians) {
        this(() -> new Translation(forwardWheel.getInches(), strafeWheel.getInches()),
                imuHeadingRadians, false);
    }

    private Odometry(Supplier<Translation> readTranslation, DoubleSupplier imuHeadingRadians,
                     boolean driveEncoders) {
        this.readTranslation = readTranslation;
        this.imuHeadingRadians = imuHeadingRadians;
        this.driveEncoders = driveEncoders;
        resetPosition();
    }

    /** Uses both configured odometry pods when available, or all four drive-wheel encoders. */
    public static Odometry withDriveEncoderFallback(HardwareMap hardwareMap,
                                                    DoubleSupplier imuHeadingRadians) {
        DcMotor forwardPod = hardwareMap.tryGet(DcMotor.class, Constants.ODO_FORWARD_NAME);
        DcMotor strafePod = hardwareMap.tryGet(DcMotor.class, Constants.ODO_STRAFE_NAME);
        if (forwardPod != null && strafePod != null && forwardPod != strafePod) {
            return new Odometry(makePodEncoder(forwardPod, Constants.ODO_FORWARD_REVERSED),
                    makePodEncoder(strafePod, Constants.ODO_STRAFE_REVERSED), imuHeadingRadians);
        }

        DcMotor fl = hardwareMap.get(DcMotor.class, Constants.FL_NAME);
        DcMotor fr = hardwareMap.get(DcMotor.class, Constants.FR_NAME);
        DcMotor rl = hardwareMap.get(DcMotor.class, Constants.RL_NAME);
        DcMotor rr = hardwareMap.get(DcMotor.class, Constants.RR_NAME);
        return fromDriveEncoders(fl::getCurrentPosition, fr::getCurrentPosition,
                rl::getCurrentPosition, rr::getCurrentPosition, imuHeadingRadians);
    }

    static Odometry fromDriveEncoders(Encoder.TickSource fl, Encoder.TickSource fr,
                                     Encoder.TickSource rl, Encoder.TickSource rr,
                                     DoubleSupplier imuHeadingRadians) {
        double inchesPerTick = Constants.ticksToInches(1.0);
        return new Odometry(() -> {
            double frontLeft = fl.getTicks();
            double frontRight = fr.getTicks();
            double rearLeft = rl.getTicks();
            double rearRight = rr.getTicks();
            double forward = (frontLeft + frontRight + rearLeft + rearRight) / 4.0;
            double strafe = (frontLeft - frontRight - rearLeft + rearRight) / 4.0;
            return new Translation(forward * inchesPerTick, strafe * inchesPerTick);
        }, imuHeadingRadians, true);
    }

    public boolean usesDriveEncoders() {
        return driveEncoders;
    }

    private static Encoder makePodEncoder(DcMotor motor, boolean reversed) {
        Encoder encoder = new Encoder(() -> {
            int ticks = motor.getCurrentPosition();
            // Undo the SDK's drive-motor direction so both localizers use the same pod direction.
            return motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -ticks : ticks;
        }, Constants.odoInchesPerTick());
        encoder.setReversed(reversed);
        return encoder;
    }

    /** Updates the pose from the latest pod and IMU readings. */
    public void updatePosition() {
        Translation translation = readTranslation.get();
        double forwardInches = translation.forwardInches;
        double strafeInches = translation.strafeInches;
        double imuHeading = imuHeadingRadians.getAsDouble();
        double deltaHeading = wrapRadians(imuHeading - previousImuHeading);

        // A CCW turn moves a pod on the right forward and a pod ahead of center to the left.
        double forward = forwardInches - previousForwardInches;
        double strafe = strafeInches - previousStrafeInches;
        if (!driveEncoders) {
            forward -= Constants.ODO_FORWARD_Y_OFFSET * deltaHeading;
            strafe += Constants.ODO_STRAFE_X_OFFSET * deltaHeading;
        }

        // Integrate the robot-relative twist over the turn, using the midpoint heading.
        double halfTurn = deltaHeading / 2.0;
        double scale = halfTurn == 0.0 ? 1.0 : Math.sin(halfTurn) / halfTurn;
        double midHeading = currentHeading + halfTurn;
        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);
        currentX += scale * (forward * cos + strafe * sin);
        currentY += scale * (-forward * sin + strafe * cos);
        currentHeading = wrapRadians(currentHeading + deltaHeading);

        previousForwardInches = forwardInches;
        previousStrafeInches = strafeInches;
        previousImuHeading = imuHeading;
    }

    public double getX() {
        return currentX;
    }

    public double getY() {
        return currentY;
    }

    /** @return heading in radians. */
    public double getHeading() {
        return currentHeading;
    }

    /** @return heading in degrees. */
    public double getHeadingDegrees() {
        return Math.toDegrees(currentHeading);
    }

    public double getForwardPodInches() {
        return previousForwardInches;
    }

    public double getStrafePodInches() {
        return previousStrafeInches;
    }

    public void resetPosition() {
        setPosition(0.0, 0.0, 0.0);
    }

    /** Sets the pose in inches and radians, using the current sensor readings as the baseline. */
    public void setPosition(double x, double y, double heading) {
        currentX = x;
        currentY = y;
        currentHeading = wrapRadians(heading);
        Translation translation = readTranslation.get();
        previousForwardInches = translation.forwardInches;
        previousStrafeInches = translation.strafeInches;
        previousImuHeading = imuHeadingRadians.getAsDouble();
    }

    private static final class Translation {
        final double forwardInches;
        final double strafeInches;

        Translation(double forwardInches, double strafeInches) {
            this.forwardInches = forwardInches;
            this.strafeInches = strafeInches;
        }
    }

    private static double wrapRadians(double radians) {
        return Math.toRadians(MathUtils.normalizeAngle(Math.toDegrees(radians)));
    }
}
