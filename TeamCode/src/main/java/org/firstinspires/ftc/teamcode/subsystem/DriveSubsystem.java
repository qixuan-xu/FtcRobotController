package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.control.TeleOpController;

/**
 * The mecanum drivetrain as a {@link Subsystem}.
 *
 * <p>Thin wrapper around the existing {@link TeleOpController} (which already does deadzone,
 * input curve, mecanum mixing and slew limiting). Commands that move the robot should require
 * this subsystem so the scheduler can arbitrate ownership.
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

    /** Robot-centric drive. @return wheel powers FL, FR, RL, RR. */
    public double[] drive(double forward, double strafe, double turn) {
        return controller.update(forward, strafe, turn);
    }

    /** Field-centric drive using the given heading (radians, CCW-positive). */
    public double[] driveFieldCentric(double forward, double strafe, double turn, double headingRad) {
        return controller.updateFieldCentric(forward, strafe, turn, headingRad);
    }

    /** ON for TeleOp (smooth), OFF for precise autonomous (see TeleOpController). */
    public void setSlewEnabled(boolean enabled) {
        controller.setSlewEnabled(enabled);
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
