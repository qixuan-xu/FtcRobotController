package org.firstinspires.ftc.teamcode.command;

import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;

/**
 * FTC Robot Movement Command Factory
 * Creates FTC SDK style commands for robot movement.
 * Provides factory methods for different movement types.
 */
public class Move {
    private DriveSubsystem drive;

    /**
     * Constructor for Move factory.
     * @param drive drive subsystem for motor output
     */
    public Move(DriveSubsystem drive) {
        this.drive = drive;
    }

    /**
     * Create a command to move the robot a specified distance using PID control with drive-encoder feedback.
     * @param encoder the drive encoder measuring travel along the direction of motion
     * @param targetDistance the target distance to move in inches (positive = forward, negative = backward)
     * @param direction the direction to move (0-360 degrees, 0=forward, 90=right, 180=backward, 270=left)
     * @param turn the turn speed while moving (-1.0 to 1.0, only affects yaw)
     * @param timeoutMs timeout in milliseconds (0 = no timeout)
     * @return MoveDistanceCommand instance
     */
    public MoveDistanceCommand moveDistance(Encoder encoder, double targetDistance,
                                          double direction, double turn, long timeoutMs) {
        return new MoveDistanceCommand(drive, encoder, targetDistance, direction, turn, timeoutMs);
    }

    /**
     * Create a command to move the robot at a specified speed for a given time with optional turn.
     * @param speed the movement speed (0.0 to 1.0)
     * @param time the time to move in seconds
     * @param direction the direction to move (0-360 degrees, 0=forward, 90=right, 180=backward, 270=left)
     * @param turn the turn speed while moving (-1.0 to 1.0, only affects yaw)
     * @return MoveSpeedTimeCommand instance
     */
    public MoveSpeedTimeCommand moveSpeedTime(double speed, double time, double direction, double turn) {
        return new MoveSpeedTimeCommand(drive, speed, time, direction, turn);
    }

    /**
     * Create a command to move the robot to a target position using odometry feedback.
     * @param odometry the odometry system for position tracking
     * @param targetX target X position in inches
     * @param targetY target Y position in inches
     * @param targetHeading target heading in degrees (-999 to keep current heading)
     * @param timeoutMs timeout in milliseconds (0 = no timeout)
     * @return MoveToPositionCommand instance
     */
    public MoveToPositionCommand moveToPosition(Odometry odometry, double targetX, double targetY,
                                              double targetHeading, long timeoutMs) {
        return new MoveToPositionCommand(drive, odometry, targetX, targetY, targetHeading, timeoutMs);
    }

    /** Uses the pose sampled by the OpMode before each scheduler loop. */
    public MoveToPositionCommand moveToPositionWithLoopOdometry(
            Odometry odometry, double targetX, double targetY, double targetHeading, long timeoutMs) {
        return new MoveToPositionCommand(
                drive, odometry, targetX, targetY, targetHeading, timeoutMs, System::nanoTime, false);
    }

    /**
     * Create a pass-through point: drive at full speed toward (x, y) and hand over to the next
     * command once within {@code Constants.PASS_RADIUS}, without stopping or settling.
     * Must be followed directly by another move command, otherwise the robot keeps driving.
     * @param targetHeading target heading in degrees ({@link MoveToPositionCommand#KEEP_HEADING} to keep)
     * @param timeoutMs timeout in milliseconds (0 = no timeout)
     */
    public MoveToPositionCommand moveThrough(Odometry odometry, double targetX, double targetY,
                                             double targetHeading, long timeoutMs) {
        return new MoveToPositionCommand(drive, odometry, targetX, targetY, targetHeading, timeoutMs)
                .passThrough(Constants.PASS_RADIUS);
    }

    /**
     * Tracks a circular arc using the pose sampled by the OpMode. Positions are inches in the
     * odometry frame. Positive sweep curves left, negative sweep curves right. Robot heading
     * interpolates independently to the target in degrees as the robot travels the arc.
     * The cruise speed is an upper target in inches per second. Zero timeout disables the timer.
     */
    public MoveArcCommand moveArcWithLoopOdometry(Odometry odometry, double startX, double startY,
                                                 double endX, double endY, double sweepDegrees,
                                                 double targetHeading, double cruiseSpeed, long timeoutMs) {
        return new MoveArcCommand(drive, odometry, startX, startY, endX, endY, sweepDegrees,
                targetHeading, cruiseSpeed, timeoutMs, System::nanoTime);
    }
}
