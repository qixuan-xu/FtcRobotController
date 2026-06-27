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

    // Ramp limiters protect the drivetrain from sudden power jumps (see Constants.MAX_ACCELERATION).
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

    public double[] update(double forwardInput, double strafeInput, double turnInput) {
        double forward = processor.process(forwardInput);
        double strafe = processor.process(strafeInput);
        double turn = processor.process(turnInput);

        if (slewEnabled) {
            // Read the limit live so Dashboard tuning of MAX_ACCELERATION takes effect.
            forwardLimiter.setMaxDelta(Constants.MAX_ACCELERATION);
            strafeLimiter.setMaxDelta(Constants.MAX_ACCELERATION);
            turnLimiter.setMaxDelta(Constants.MAX_ACCELERATION);
            forward = forwardLimiter.calculate(forward);
            strafe = strafeLimiter.calculate(strafe);
            turn = turnLimiter.calculate(turn);
        }

        double[] powers = DriveMath.mecanum(forward, strafe, turn);
        if (driveHardware != null) {
            driveHardware.setPowers(powers);
        }
        return powers;
    }

    /**
     * Enables/disables ramp limiting. Keep it ON for TeleOp (smooth, gear-friendly driving);
     * turn it OFF for precise autonomous so PID output isn't slowed near the target.
     */
    public void setSlewEnabled(boolean enabled) {
        this.slewEnabled = enabled;
    }

    /**
     * Field-centric drive: the translation inputs are interpreted relative to the field
     * and rotated into the robot frame using the current heading.
     *
     * @param forwardInput field-relative forward (+ away from driver)
     * @param strafeInput  field-relative strafe (+ left)
     * @param turnInput    rotation
     * @param headingRad   robot heading in radians, CCW-positive (e.g. from the IMU)
     * @return wheel powers in FL, FR, RL, RR order
     */
    public double[] updateFieldCentric(double forwardInput, double strafeInput,
                                       double turnInput, double headingRad) {
        double[] robotFrame = DriveMath.rotateToRobotFrame(forwardInput, strafeInput, headingRad);
        return update(robotFrame[0], robotFrame[1], turnInput);
    }

    public void stop() {
        forwardLimiter.reset();
        strafeLimiter.reset();
        turnLimiter.reset();
        if (driveHardware != null) {
            driveHardware.stop();
        }
    }
}
