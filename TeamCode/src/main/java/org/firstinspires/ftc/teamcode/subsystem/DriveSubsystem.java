package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.control.TeleOpController;

/**
 * The mecanum drivetrain as a {@link Subsystem}.
 *
 * <p>The TeleOp methods apply deadzone, input curve, and slew limiting. Autonomous commands use
 * the raw methods so closed-loop output is not distorted by joystick processing. Commands that
 * move the robot should require this subsystem so the scheduler can arbitrate ownership.
 *
 * <p>Coordinate convention: +forward, +strafe right, +turn counter-clockwise.
 */
public class DriveSubsystem implements Subsystem {
    private final TeleOpController controller;

    /** Builds the drivetrain from the FTC HardwareMap (FL, FR, RL, RR per Constants). */
    public DriveSubsystem(HardwareMap hardwareMap) {
        this(new TeleOpController(hardwareMap));
    }

    /** Wraps a preconfigured controller (used for tests/simulation injection). */
    public DriveSubsystem(TeleOpController controller) {
        this.controller = controller;
    }

    /** Robot-centric TeleOp drive with driver input shaping. */
    public double[] drive(double forward, double strafe, double turn) {
        return controller.update(forward, strafe, turn);
    }

    /** Field-centric TeleOp drive using the given heading (radians, CCW-positive). */
    public double[] driveFieldCentric(double forward, double strafe, double turn, double headingRad) {
        return controller.updateFieldCentric(forward, strafe, turn, headingRad);
    }

    /** Robot-centric autonomous drive without joystick deadzone, curve, or slew limiting. */
    public double[] driveRaw(double forward, double strafe, double turn) {
        return controller.updateRaw(forward, strafe, turn);
    }

    /** Field-centric autonomous drive without joystick processing. */
    public double[] driveFieldCentricRaw(double forward, double strafe, double turn,
                                         double headingRad) {
        return controller.updateFieldCentricRaw(forward, strafe, turn, headingRad);
    }

    /** Enables/disables ramp limiting for the TeleOp methods; raw methods always bypass it. */
    public void setSlewEnabled(boolean enabled) {
        controller.setSlewEnabled(enabled);
    }

    /** Resets TeleOp ramp state to zero (normally called when a default drive command starts). */
    public void resetTeleOpSlew() {
        controller.resetSlew();
    }

    public void stop() {
        controller.stop();
    }

    /** Exposes the underlying controller if low-level access is needed. */
    public TeleOpController getController() {
        return controller;
    }

    @Override
    public void periodic() {
        // Drivetrain is driven directly by commands; nothing to do continuously.
    }
}
