package org.firstinspires.ftc.teamcode.command;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.Collections;
import java.util.Set;

import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;

/**
 * Default command for the drivetrain: reads the gamepad sticks every loop and drives.
 *
 * <p>Set it as the drive subsystem's default command; the scheduler runs it whenever no other
 * command owns the drive. Pass a {@link RobotIMU} for field-centric driving, or {@code null}
 * for robot-centric.
 *
 * <p>It never finishes on its own ({@link #isFinished()} is always false) — the scheduler simply
 * interrupts it when an action command requiring the drivetrain is scheduled.
 */
public class DefaultDriveCommand implements Command {
    private final DriveSubsystem drive;
    private final Gamepad gamepad;
    private final RobotIMU imu; // null = robot-centric

    public DefaultDriveCommand(DriveSubsystem drive, Gamepad gamepad) {
        this(drive, gamepad, null);
    }

    public DefaultDriveCommand(DriveSubsystem drive, Gamepad gamepad, RobotIMU imu) {
        this.drive = drive;
        this.gamepad = gamepad;
        this.imu = imu;
    }

    @Override
    public void initialize() {
        drive.resetTeleOpSlew();
    }

    @Override
    public void execute() {
        double forward = -gamepad.left_stick_y; // stick up is negative
        double strafe = gamepad.left_stick_x;
        // Gamepad X is positive to the right (clockwise); drive convention is CCW-positive.
        double turn = -gamepad.right_stick_x;

        if (imu != null) {
            drive.driveFieldCentric(forward, strafe, turn, imu.getHeadingRadians());
        } else {
            drive.drive(forward, strafe, turn);
        }
    }

    @Override
    public boolean isFinished() {
        return false; // runs until interrupted
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }
}
