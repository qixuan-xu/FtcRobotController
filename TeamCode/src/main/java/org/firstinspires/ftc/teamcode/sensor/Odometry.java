package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * Three-wheel dead-wheel odometry (三轮里程计)
 *
 * <p>Tracks robot pose (x, y, heading) from three encoder pods:
 * <ul>
 *   <li>Two parallel pods (left / right) — forward travel and, by their difference, heading.</li>
 *   <li>One perpendicular pod (back) — strafe travel.</li>
 * </ul>
 *
 * <p>Heading source:
 * <ul>
 *   <li>By default heading is integrated from the parallel-pod difference.</li>
 *   <li>If a {@link RobotIMU} is attached via {@link #setIMU(RobotIMU)}, heading deltas
 *       come from the IMU instead (drift-free), while the pods still provide position.</li>
 * </ul>
 *
 * <p>Coordinate frame: +X forward, +Y right/strafe, heading in radians CCW-positive.
 * Units: inches.
 *
 * <p>里程计也是一个 {@link Subsystem}：在 OpMode 里 {@code scheduler.register(odometry)} 之后，
 * 调度器每圈都会在命令执行之前调用 {@link #periodic()} 更新位姿，所以所有命令读到的都是这一圈的
 * 最新位置，等待、TeleOp 期间也不会断更。没有命令会"占用"里程计（它只被读），所以不要把它
 * 放进任何命令的 {@code getRequirements()}。
 */
public class Odometry implements Subsystem {
    private final Encoder leftWheel;
    private final Encoder rightWheel;
    private final Encoder backWheel;

    private RobotIMU imu;            // optional, null = pod-derived heading
    private double prevImuHeading;

    private double currentX;
    private double currentY;
    private double currentHeading;   // radians

    private double prevLeftPos;
    private double prevRightPos;
    private double prevBackPos;

    private long updateCount;        // +1 per updatePosition(); lets commands detect stale poses

    /**
     * Builds odometry from the HardwareMap using the pod names/directions in Constants.
     */
    public Odometry(HardwareMap hardwareMap) {
        this(
                makeEncoder(hardwareMap, Constants.ODO_LEFT_NAME, Constants.ODO_LEFT_REVERSED),
                makeEncoder(hardwareMap, Constants.ODO_RIGHT_NAME, Constants.ODO_RIGHT_REVERSED),
                makeEncoder(hardwareMap, Constants.ODO_BACK_NAME, Constants.ODO_BACK_REVERSED));
    }

    /**
     * Constructor with explicit encoders (used for custom wiring, tests and the simulator).
     */
    public Odometry(Encoder leftWheel, Encoder rightWheel, Encoder backWheel) {
        this.leftWheel = leftWheel;
        this.rightWheel = rightWheel;
        this.backWheel = backWheel;

        this.currentX = 0.0;
        this.currentY = 0.0;
        this.currentHeading = 0.0;

        this.prevLeftPos = leftWheel.getInches();
        this.prevRightPos = rightWheel.getInches();
        this.prevBackPos = backWheel.getInches();
    }

    private static Encoder makeEncoder(HardwareMap hardwareMap, String name, boolean reversed) {
        Encoder encoder = new Encoder(hardwareMap.get(DcMotor.class, name), Constants.odoInchesPerTick());
        encoder.setReversed(reversed);
        return encoder;
    }

    /** Attaches an IMU; subsequent heading deltas come from the IMU instead of the pods. */
    public void setIMU(RobotIMU imu) {
        this.imu = imu;
        if (imu != null) {
            this.prevImuHeading = imu.getHeadingRadians();
        }
    }

    /**
     * Updates the pose from the latest encoder (and optional IMU) readings.
     * Call once every control loop.
     */
    public void updatePosition() {
        double leftPos = leftWheel.getInches();
        double rightPos = rightWheel.getInches();
        double backPos = backWheel.getInches();

        double deltaLeft = leftPos - prevLeftPos;
        double deltaRight = rightPos - prevRightPos;
        double deltaBack = backPos - prevBackPos;

        // Heading change: IMU if available, otherwise from parallel-pod difference.
        double deltaHeading;
        if (imu != null) {
            double imuHeading = imu.getHeadingRadians();
            deltaHeading = wrapRadians(imuHeading - prevImuHeading);
            prevImuHeading = imuHeading;
        } else {
            double trackWidth = Math.max(0.001, Math.abs(Constants.TRACK_WIDTH));
            deltaHeading = (deltaRight - deltaLeft) / trackWidth;
        }

        // Local movement: X forward, Y right. The perpendicular pod is mounted at an
        // X offset from the rotation center. With CCW-positive heading, that point moves
        // -offset * deltaHeading in the robot-right direction during a pure rotation.
        double deltaForwardLocal = (deltaLeft + deltaRight) / 2.0;
        double deltaStrafeLocal = deltaBack + Constants.LATERAL_OFFSET * deltaHeading;

        // Rotate robot-frame (+forward, +right) motion into the field frame. Heading is
        // CCW-positive, so a robot facing +90 degrees points toward field -Y.
        double midHeading = currentHeading + deltaHeading / 2.0;
        double cos = Math.cos(midHeading);
        double sin = Math.sin(midHeading);
        currentX += deltaForwardLocal * cos + deltaStrafeLocal * sin;
        currentY += -deltaForwardLocal * sin + deltaStrafeLocal * cos;

        currentHeading += deltaHeading;
        currentHeading = wrapRadians(currentHeading);

        prevLeftPos = leftPos;
        prevRightPos = rightPos;
        prevBackPos = backPos;
        updateCount++;
    }

    /** Called by the scheduler once per loop, before any command runs. */
    @Override
    public void periodic() {
        updatePosition();
    }

    /**
     * How many times the pose has been updated. A command can compare this between loops to tell
     * whether someone (normally the scheduler) already refreshed the pose this loop.
     */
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

    /** Reset pose to (0, 0, 0). */
    public void resetPosition() {
        setPosition(0.0, 0.0, 0.0);
    }

    /**
     * Set pose manually.
     * @param x X position in inches
     * @param y Y position in inches
     * @param heading heading in radians
     */
    public void setPosition(double x, double y, double heading) {
        currentX = x;
        currentY = y;
        currentHeading = wrapRadians(heading);

        prevLeftPos = leftWheel.getInches();
        prevRightPos = rightWheel.getInches();
        prevBackPos = backWheel.getInches();
        if (imu != null) {
            prevImuHeading = imu.getHeadingRadians();
        }
    }

    private static double wrapRadians(double radians) {
        return Math.toRadians(MathUtils.normalizeAngle(Math.toDegrees(radians)));
    }
}
