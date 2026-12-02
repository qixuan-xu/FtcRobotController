package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;

/**
 * Command to move robot to a target pose (x, y, heading) using odometry feedback.
 *
 * <p>Drives field-relative PID output rotated into the robot frame, and only declares itself
 * finished once it has stayed within tolerance (Constants.POSITION_TOLERANCE /
 * HEADING_TOLERANCE) continuously for Constants.POSITION_SETTLING_MS — this avoids the
 * "finished too early / jitter at the target" problem.
 */
public class MoveToPositionCommand implements Command {
    private DriveSubsystem drive;
    private Odometry odometry;
    private double targetX;
    private double targetY;
    private double targetHeading;
    private long timeoutMs;

    private PID pidX;
    private PID pidY;
    private PID pidHeading;
    private long startTime;
    private long lastTime;
    private long settleStart = -1;   // when we first entered tolerance (-1 = not yet)
    private boolean finished = false;
    private long lastSeenOdometryUpdate;

    /**
     * Constructor for MoveToPositionCommand.
     * @param drive drive subsystem for motor output
     * @param odometry odometry system for position tracking
     * @param targetX target X position in inches
     * @param targetY target Y position in inches
     * @param targetHeading target heading in degrees (-999 to keep current heading)
     * @param timeoutMs timeout in milliseconds (0 = no timeout)
     */
    public MoveToPositionCommand(DriveSubsystem drive, Odometry odometry,
                                double targetX, double targetY, double targetHeading, long timeoutMs) {
        this.drive = drive;
        this.odometry = odometry;
        this.targetX = targetX;
        this.targetY = targetY;
        this.targetHeading = targetHeading;
        this.timeoutMs = timeoutMs;

        this.pidX = new PID(Constants.TRANSLATION_KP, Constants.TRANSLATION_KI,
                Constants.TRANSLATION_KD);
        this.pidY = new PID(Constants.TRANSLATION_KP, Constants.TRANSLATION_KI,
                Constants.TRANSLATION_KD);
        this.pidHeading = new PID(Constants.HEADING_KP, Constants.HEADING_KI,
                Constants.HEADING_KD);
    }

    @Override
    public void initialize() {
        pidX.reset();
        pidY.reset();
        pidHeading.reset();
        startTime = System.currentTimeMillis();
        lastTime = startTime;
        settleStart = -1;
        finished = false;
        // Treat whatever pose exists right now as "seen": if the scheduler updates odometry before
        // our first execute(), we use that; otherwise execute() refreshes it itself.
        lastSeenOdometryUpdate = odometry.getUpdateCount();
    }

    @Override
    public void execute() {
        long currentTime = System.currentTimeMillis();

        // Check timeout
        if (timeoutMs > 0 && currentTime - startTime >= timeoutMs) {
            finished = true;
            return;
        }

        // Measure the real loop time instead of assuming a fixed interval.
        double dt = (currentTime - lastTime) / 1000.0;
        lastTime = currentTime;

        // Normally the scheduler already refreshed odometry this loop (it is a registered
        // subsystem). If nobody did — e.g. an OpMode forgot scheduler.register(odometry) — update it
        // here so the command still works. Never update twice: encoder/IMU reads cost loop time.
        if (odometry.getUpdateCount() == lastSeenOdometryUpdate) {
            odometry.updatePosition();
        }
        lastSeenOdometryUpdate = odometry.getUpdateCount();

        double currentX = odometry.getX();
        double currentY = odometry.getY();
        double currentHeading = odometry.getHeadingDegrees();

        // Calculate errors
        double errorX = targetX - currentX;
        double errorY = targetY - currentY;
        double errorHeading = (targetHeading != -999) ? MathUtils.normalizeAngle(targetHeading - currentHeading) : 0;

        // Settling: must stay within tolerance continuously before declaring "arrived".
        boolean withinTolerance =
                Math.abs(errorX) < Constants.POSITION_TOLERANCE
                        && Math.abs(errorY) < Constants.POSITION_TOLERANCE
                        && Math.abs(errorHeading) < Constants.HEADING_TOLERANCE;
        if (withinTolerance) {
            if (settleStart < 0) {
                settleStart = currentTime;
            }
            if (currentTime - settleStart >= Constants.POSITION_SETTLING_MS) {
                finished = true;
                return;
            }
            // else: keep running PID below to hold position until settled.
        } else {
            settleStart = -1; // drifted back out, restart the timer
        }

        // PID produces a velocity command in FIELD coordinates.
        double fieldVx = pidX.update(targetX, currentX, dt);
        double fieldVy = pidY.update(targetY, currentY, dt);
        double turn = (targetHeading != -999) ? pidHeading.update(errorHeading, 0.0, dt) : 0.0;

        // Both odometry and drivetrain use +X forward, +Y right and CCW-positive heading.
        double[] robotFrame = DriveMath.rotateToRobotFrame(
                fieldVx, fieldVy, odometry.getHeading());
        double forward = robotFrame[0];
        double strafe = robotFrame[1];

        // Clamp values
        forward = MathUtils.clamp(forward, -1.0, 1.0);
        strafe = MathUtils.clamp(strafe, -1.0, 1.0);
        turn = MathUtils.clamp(turn, -1.0, 1.0);

        // PID output is already conditioned; joystick shaping would distort it.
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
