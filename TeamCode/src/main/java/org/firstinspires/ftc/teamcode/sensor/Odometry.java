package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Odometry for three pods, two pods with REV Hub yaw, or drive encoders with REV Hub yaw.
 * Register it with the scheduler or update it explicitly once per OpMode loop.
 *
 * <p>Coordinates are in inches, with +X forward and +Y right at zero heading.
 * Heading is in radians, counterclockwise-positive.
 */
public class Odometry implements Subsystem {
    private enum EncoderLayout { THREE_POD, TWO_POD, DRIVE }

    private final Supplier<Translation> readTranslation;
    private final DoubleSupplier configuredYaw;
    private final EncoderLayout layout;
    private RobotIMU imu;
    private long updateCount;

    private double currentX;
    private double currentY;
    private double currentHeading;

    private double previousForwardInches;
    private double previousStrafeInches;
    private double previousRotationMeasurement;

    /** Uses the configured three-pod set when present, or the two pods and Hub IMU. */
    public Odometry(HardwareMap hardwareMap) {
        this(hardwareMap, hasThreePods(hardwareMap));
    }

    private Odometry(HardwareMap hardwareMap, boolean threePods) {
        this(threePods ? threePodTranslation(
                        makeThreePodEncoder(hardwareMap, Constants.ODO_LEFT_NAME, Constants.ODO_LEFT_REVERSED),
                        makeThreePodEncoder(hardwareMap, Constants.ODO_RIGHT_NAME, Constants.ODO_RIGHT_REVERSED),
                        makeThreePodEncoder(hardwareMap, Constants.ODO_BACK_NAME, Constants.ODO_BACK_REVERSED))
                : twoPodTranslation(
                        makePodEncoder(hardwareMap.get(DcMotor.class, Constants.ODO_FORWARD_NAME),
                                Constants.ODO_FORWARD_REVERSED),
                        makePodEncoder(hardwareMap.get(DcMotor.class, Constants.ODO_STRAFE_NAME),
                                Constants.ODO_STRAFE_REVERSED)),
                threePods ? null : new RobotIMU(hardwareMap)::getHeadingRadians,
                threePods ? EncoderLayout.THREE_POD : EncoderLayout.TWO_POD);
    }

    public Odometry(Encoder leftWheel, Encoder rightWheel, Encoder backWheel) {
        this(threePodTranslation(leftWheel, rightWheel, backWheel), null, EncoderLayout.THREE_POD);
    }

    /** Builds odometry from explicit pods and a CCW-positive yaw source in radians. */
    public Odometry(Encoder forwardWheel, Encoder strafeWheel, DoubleSupplier imuHeadingRadians) {
        this(twoPodTranslation(forwardWheel, strafeWheel), imuHeadingRadians, EncoderLayout.TWO_POD);
    }

    private Odometry(Supplier<Translation> readTranslation, DoubleSupplier configuredYaw,
                     EncoderLayout layout) {
        this.readTranslation = readTranslation;
        this.configuredYaw = configuredYaw;
        this.layout = layout;
        resetPosition();
    }

    public static boolean hasThreePods(HardwareMap hardwareMap) {
        DcMotor left = hardwareMap.tryGet(DcMotor.class, Constants.ODO_LEFT_NAME);
        DcMotor right = hardwareMap.tryGet(DcMotor.class, Constants.ODO_RIGHT_NAME);
        DcMotor back = hardwareMap.tryGet(DcMotor.class, Constants.ODO_BACK_NAME);
        return left != null && right != null && back != null
                && left != right && left != back && right != back;
    }

    private static Supplier<Translation> threePodTranslation(Encoder left, Encoder right, Encoder back) {
        return () -> {
            double leftInches = left.getInches();
            double rightInches = right.getInches();
            return new Translation((leftInches + rightInches) / 2.0, back.getInches(),
                    rightInches - leftInches);
        };
    }

    private static Supplier<Translation> twoPodTranslation(Encoder forward, Encoder strafe) {
        return () -> new Translation(forward.getInches(), strafe.getInches(), 0.0);
    }

    private static Encoder makeThreePodEncoder(HardwareMap hardwareMap, String name, boolean reversed) {
        Encoder encoder = new Encoder(hardwareMap.get(DcMotor.class, name), Constants.threePodInchesPerTick());
        encoder.setReversed(reversed);
        return encoder;
    }

    /** Uses the supplied IMU for heading. Passing null restores the configured heading source. */
    public void setIMU(RobotIMU imu) {
        this.imu = imu;
        previousRotationMeasurement = readRotationMeasurement(readTranslation.get());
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
            return new Translation(forward * inchesPerTick, strafe * inchesPerTick, 0.0);
        }, imuHeadingRadians, EncoderLayout.DRIVE);
    }

    public boolean usesDriveEncoders() {
        return layout == EncoderLayout.DRIVE;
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
        double rotationMeasurement = readRotationMeasurement(translation);
        double change = rotationMeasurement - previousRotationMeasurement;
        double deltaHeading = imu != null || configuredYaw != null
                ? wrapRadians(change)
                : change / Math.max(0.001, Math.abs(Constants.TRACK_WIDTH));

        // A CCW turn moves a pod on the right forward and a pod ahead of center to the left.
        double forward = forwardInches - previousForwardInches;
        double strafe = strafeInches - previousStrafeInches;
        if (layout == EncoderLayout.TWO_POD) {
            forward -= Constants.ODO_FORWARD_Y_OFFSET * deltaHeading;
            strafe += Constants.ODO_STRAFE_X_OFFSET * deltaHeading;
        } else if (layout == EncoderLayout.THREE_POD) {
            strafe += Constants.LATERAL_OFFSET * deltaHeading;
        }

        // Integrate the robot-relative twist over the turn, using the midpoint heading.
        double halfTurn = deltaHeading / 2.0;
        double scale = layout == EncoderLayout.THREE_POD || halfTurn == 0.0
                ? 1.0 : Math.sin(halfTurn) / halfTurn;
        double midHeading = currentHeading + halfTurn;
        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);
        currentX += scale * (forward * cos + strafe * sin);
        currentY += scale * (-forward * sin + strafe * cos);
        currentHeading = wrapRadians(currentHeading + deltaHeading);

        previousForwardInches = forwardInches;
        previousStrafeInches = strafeInches;
        previousRotationMeasurement = rotationMeasurement;
        updateCount++;
    }

    private double readRotationMeasurement(Translation translation) {
        if (imu != null) {
            return imu.getHeadingRadians();
        }
        if (configuredYaw != null) {
            return configuredYaw.getAsDouble();
        }
        return translation.parallelDifference;
    }

    @Override
    public void periodic() {
        updatePosition();
    }

    public long getUpdateCount() {
        return updateCount;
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
        previousRotationMeasurement = readRotationMeasurement(translation);
    }

    private static final class Translation {
        final double forwardInches;
        final double strafeInches;
        final double parallelDifference;

        Translation(double forwardInches, double strafeInches, double parallelDifference) {
            this.forwardInches = forwardInches;
            this.strafeInches = strafeInches;
            this.parallelDifference = parallelDifference;
        }
    }

    private static double wrapRadians(double radians) {
        return Math.toRadians(MathUtils.normalizeAngle(Math.toDegrees(radians)));
    }
}
