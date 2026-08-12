package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.control.PID;

/**
 * Command to move the robot a specified distance using PID control with drive-encoder feedback.
 * FTC SDK style command implementation.
 */
public class MoveDistanceCommand implements Command {
    private DriveSubsystem drive;
    private Encoder encoder;
    private double targetDistance;
    private double direction;
    private double turn;
    private long timeoutMs;

    private PID pid;
    private double startPosition;
    private double targetPosition;
    private long startTime;
    private long lastTime;
    private boolean finished = false;

    /**
     * Constructor for MoveDistanceCommand.
     * @param drive drive subsystem for motor output
     * @param encoder drive encoder measuring travel along the direction of motion (inches)
     * @param targetDistance target distance in inches (positive = forward, negative = backward)
     * @param direction direction to move (0-360 degrees, 0=forward, 90=right, 180=backward, 270=left)
     * @param turn turn speed while moving (-1.0 to 1.0, positive = counter-clockwise)
     * @param timeoutMs timeout in milliseconds (0 = no timeout)
     */
    public MoveDistanceCommand(DriveSubsystem drive, Encoder encoder,
                              double targetDistance, double direction, double turn, long timeoutMs) {
        this.drive = drive;
        this.encoder = encoder;
        this.targetDistance = targetDistance;
        this.direction = direction;
        this.turn = MathUtils.clamp(turn, -1.0, 1.0);
        this.timeoutMs = timeoutMs;

        this.pid = new PID(); // Uses Constants.DRIVE_KP, KI, KD
    }

    @Override
    public void initialize() {
        pid.reset();
        startPosition = encoder.getInches();
        targetPosition = startPosition + targetDistance;
        startTime = System.currentTimeMillis();
        lastTime = startTime;
        finished = false;
    }

    @Override
    public void execute() {
        long currentTime = System.currentTimeMillis();

        // Check timeout
        if (timeoutMs > 0 && currentTime - startTime >= timeoutMs) {
            finished = true;
            return;
        }

        double currentPosition = encoder.getInches();
        double error = targetPosition - currentPosition;

        // Check if close enough to target
        if (Math.abs(error) < Constants.DISTANCE_TOLERANCE) {
            finished = true;
            return;
        }

        // Measure the real loop time instead of assuming a fixed interval.
        double dt = (currentTime - lastTime) / 1000.0;
        lastTime = currentTime;

        // PID control for speed
        double speed = pid.update(targetPosition, currentPosition, dt);
        speed = MathUtils.clamp(speed, -1.0, 1.0);

        // Calculate x and y components based on direction
        double directionRad = Math.toRadians(direction);
        double forward = Math.cos(directionRad) * speed;
        double strafe = Math.sin(directionRad) * speed;

        drive.driveRaw(forward, strafe, turn);
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop(); // Always stop motors immediately.
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }
}
