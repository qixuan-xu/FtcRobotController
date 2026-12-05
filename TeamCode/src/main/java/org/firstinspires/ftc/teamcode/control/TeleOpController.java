package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.DriveHardware;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;
import org.firstinspires.ftc.teamcode.input.InputProcessor;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.SlewRateLimiter;

public class TeleOpController {

    private final InputProcessor processor;
    private final DriveHardware driveHardware;

    // Time-based ramp limiters protect the drivetrain from sudden power jumps.
    private final SlewRateLimiter forwardLimiter = new SlewRateLimiter(Constants.MAX_ACCELERATION);
    private final SlewRateLimiter strafeLimiter = new SlewRateLimiter(Constants.MAX_ACCELERATION);
    private final SlewRateLimiter turnLimiter = new SlewRateLimiter(Constants.MAX_ACCELERATION);
    private boolean slewEnabled = Constants.DRIVE_SLEW_ENABLED;

    public TeleOpController() {
        this(null, Constants.DEADZONE, Constants.CURVE_POWER);
    }

    /** Creates a controller connected to FL, FR, RL and RR in the FTC HardwareMap. */
    public TeleOpController(HardwareMap hardwareMap) {
        this(new DriveHardware(hardwareMap), Constants.DEADZONE, Constants.CURVE_POWER);
    }

    /** Allows a preconfigured drivetrain (including custom motor names) to be connected. */
    public TeleOpController(DriveHardware driveHardware) {
        this(driveHardware, Constants.DEADZONE, Constants.CURVE_POWER);
    }

    // 保留旧的构造函数，供模拟器和纯逻辑测试使用。
    public TeleOpController(double deadzone, double curvePower) {
        this(null, deadzone, curvePower);
    }

    public TeleOpController(DriveHardware driveHardware, double deadzone, double curvePower) {
        this.processor = new InputProcessor(deadzone, curvePower);
        this.driveHardware = driveHardware;
    }

    /**
     * Applies driver-oriented input shaping, then sends a robot-relative command.
     * Positive axes are forward, right strafe, and counter-clockwise turn.
     */
    public double[] update(double forwardInput, double strafeInput, double turnInput) {
        double[] inputs = processDriverInputs(forwardInput, strafeInput, turnInput);
        return updateRaw(inputs[0], inputs[1], inputs[2]);
    }

    /** Shapes the driver's translation and uses the controller's turn power directly. */
    public double[] updateWithTurnPower(double forwardInput, double strafeInput, double turnPower) {
        double[] translation = processDriverInputs(forwardInput, strafeInput, 0.0);
        return updateRaw(translation[0], translation[1], turnPower);
    }

    private double[] processDriverInputs(double forwardInput, double strafeInput, double turnInput) {
        double forward = processor.process(forwardInput);
        double strafe = processor.process(strafeInput);
        double turn = processor.process(turnInput);
        if (slewEnabled) {
            // Read the limit live so Dashboard tuning of MAX_ACCELERATION takes effect.
            forwardLimiter.setRatePerSecond(Constants.MAX_ACCELERATION);
            strafeLimiter.setRatePerSecond(Constants.MAX_ACCELERATION);
            turnLimiter.setRatePerSecond(Constants.MAX_ACCELERATION);
            forward = forwardLimiter.calculate(forward);
            strafe = strafeLimiter.calculate(strafe);
            turn = turnLimiter.calculate(turn);
        }
        return new double[]{forward, strafe, turn};
    }

    /**
     * Sends a robot-relative chassis command without joystick deadzone, curve, or slew limiting.
     * Use this path for autonomous controllers whose output is already conditioned.
     * Positive axes are forward, right strafe, and counter-clockwise turn.
     */
    public double[] updateRaw(double forward, double strafe, double turn) {
        // Mecanum strafing is slower than driving forward; scale it up so the requested
        // direction is the direction actually driven (Constants.STRAFE_MULTIPLIER).
        double[] powers = DriveMath.mecanum(forward, strafe * strafeMultiplier(), turn);
        if (driveHardware != null) {
            driveHardware.setPowers(powers);
        }
        return powers;
    }

    /** Live {@link Constants#STRAFE_MULTIPLIER}, falling back to 1.0 if it is not a sane value. */
    public static double strafeMultiplier() {
        double m = Constants.STRAFE_MULTIPLIER;
        return (m >= 0.5 && m <= 2.0) ? m : 1.0;
    }

    /** Enables/disables ramp limiting for driver-shaped updates; raw updates always bypass it. */
    public void setSlewEnabled(boolean enabled) {
        if (enabled && !slewEnabled) {
            resetSlew();
        }
        this.slewEnabled = enabled;
    }

    /** Restarts all driver ramp channels from zero. */
    public void resetSlew() {
        forwardLimiter.reset();
        strafeLimiter.reset();
        turnLimiter.reset();
    }

    /**
     * Field-centric drive: the translation inputs are interpreted relative to the field
     * and rotated into the robot frame using the current heading.
     *
     * @param forwardInput field-relative forward (+ away from driver)
     * @param strafeInput  field-relative strafe (+ right)
     * @param turnInput    rotation (+ counter-clockwise)
     * @param headingRad   robot heading in radians, CCW-positive (e.g. from the IMU)
     * @return wheel powers in FL, FR, RL, RR order
     */
    public double[] updateFieldCentric(double forwardInput, double strafeInput,
                                       double turnInput, double headingRad) {
        // Shape the driver's FIELD-frame axes before rotation. Applying a nonlinear curve to the
        // already-rotated axes would change the requested field direction.
        double[] inputs = processDriverInputs(forwardInput, strafeInput, turnInput);
        return updateFieldCentricRaw(inputs[0], inputs[1], inputs[2], headingRad);
    }

    /** Field-centric equivalent of {@link #updateRaw(double, double, double)}. */
    public double[] updateFieldCentricRaw(double forward, double strafe, double turn,
                                          double headingRad) {
        double[] robotFrame = DriveMath.rotateToRobotFrame(forward, strafe, headingRad);
        return updateRaw(robotFrame[0], robotFrame[1], turn);
    }

    public void stop() {
        resetSlew();
        if (driveHardware != null) {
            driveHardware.stop();
        }
    }
}
