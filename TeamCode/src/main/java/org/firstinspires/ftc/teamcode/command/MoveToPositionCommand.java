package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Set;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;

/**
 * Command to move robot to a target pose (x, y, heading) using odometry feedback.
 *
 * <p><b>Straight line.</b> The X and Y PID outputs are treated as one field-relative vector and
 * scaled down together when it is longer than {@link Constants#MAX_MOTOR_POWER}, so the robot
 * always heads straight at the target. The final command (turning included) is then scaled so no
 * wheel exceeds MAX_MOTOR_POWER. (Clamping X and Y separately would saturate both at full
 * power and send the robot off at 45° first, then straight along the remaining axis.)
 *
 * <p><b>Stop point (default).</b> Only declares itself finished once it has stayed within
 * tolerance (Constants.POSITION_TOLERANCE / HEADING_TOLERANCE) continuously for
 * Constants.POSITION_SETTLING_MS — this avoids the "finished too early / jitter at the target"
 * problem — and stops the motors when it ends.
 *
 * <p><b>Pass-through point</b> ({@link #passThrough(double)}). Drives at full power straight at
 * the target and finishes as soon as the robot is within the given radius: no slowing down, no
 * settling, heading tolerance ignored. It does <i>not</i> stop the motors when it finishes
 * normally, so the next move command takes over without a jerk. Therefore a pass-through move
 * must be followed directly by another move command (RoutineLoader enforces this for routine
 * files); if it is interrupted it stops the motors like any other command.
 */
public class MoveToPositionCommand implements Command {
    /** Marker for "keep whatever heading the robot has". */
    public static final double KEEP_HEADING = -999;

    private DriveSubsystem drive;
    private Odometry odometry;
    private double targetX;
    private double targetY;
    private double targetHeading;
    private long timeoutMs;
    private double passRadius;       // 0 = stop at the target; > 0 = pass-through within this radius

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
     * @param targetHeading target heading in degrees ({@link #KEEP_HEADING} to keep current heading)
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
        // X/Y are limited together as a vector in execute(); per-axis clamping here would
        // distort the direction.
        this.pidX.setOutputLimits(-Double.MAX_VALUE, Double.MAX_VALUE);
        this.pidY.setOutputLimits(-Double.MAX_VALUE, Double.MAX_VALUE);
        this.pidHeading = new PID(Constants.HEADING_KP, Constants.HEADING_KI,
                Constants.HEADING_KD);
    }

    /**
     * Turns this into a pass-through point: full speed, finished once within {@code radiusInches}
     * of the target, and the motors keep running for the next move command.
     * @return this, for chaining
     */
    public MoveToPositionCommand passThrough(double radiusInches) {
        if (!(radiusInches > 0.0) || Double.isInfinite(radiusInches)) {
            throw new IllegalArgumentException("pass-through radius must be a positive number");
        }
        this.passRadius = radiusInches;
        return this;
    }

    public boolean isPassThrough() {
        return passRadius > 0.0;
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
        boolean keepHeading = targetHeading == KEEP_HEADING;
        double errorHeading = keepHeading ? 0 : MathUtils.normalizeAngle(targetHeading - currentHeading);
        double distance = Math.hypot(errorX, errorY);
        double maxPower = maxTranslationPower();

        double fieldVx;
        double fieldVy;
        if (isPassThrough()) {
            if (distance < passRadius) {
                // Close enough: hand over to the next move without touching the motors.
                finished = true;
                return;
            }
            // Full speed straight at the target; no PID braking on the way in.
            fieldVx = errorX / distance * maxPower;
            fieldVy = errorY / distance * maxPower;
        } else {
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

            // PID produces a velocity command in FIELD coordinates. Limit it as one vector so
            // the direction (straight at the target) is kept when it saturates.
            fieldVx = pidX.update(targetX, currentX, dt);
            fieldVy = pidY.update(targetY, currentY, dt);
            double magnitude = Math.hypot(fieldVx, fieldVy);
            if (magnitude > maxPower) {
                fieldVx *= maxPower / magnitude;
                fieldVy *= maxPower / magnitude;
            }
        }
        double turn = keepHeading ? 0.0 : pidHeading.update(errorHeading, 0.0, dt);

        // Both odometry and drivetrain use +X forward, +Y right and CCW-positive heading.
        double[] robotFrame = DriveMath.rotateToRobotFrame(
                fieldVx, fieldVy, odometry.getHeading());
        double forward = robotFrame[0];
        double strafe = robotFrame[1];

        // Clamp values
        forward = MathUtils.clamp(forward, -1.0, 1.0);
        strafe = MathUtils.clamp(strafe, -1.0, 1.0);
        turn = MathUtils.clamp(turn, -1.0, 1.0);

        // MAX_MOTOR_POWER caps the whole command, turning included. On a mecanum drive the
        // strongest wheel gets |forward| + |strafe| + |turn| (strafe after the STRAFE_MULTIPLIER
        // that updateRaw applies), so scale all three together. At the default of 1.0 this is
        // exactly the normalization DriveMath does anyway.
        double wheelMax = Math.abs(forward)
                + Math.abs(strafe) * TeleOpController.strafeMultiplier() + Math.abs(turn);
        if (wheelMax > maxPower) {
            double scale = maxPower / wheelMax;
            forward *= scale;
            strafe *= scale;
            turn *= scale;
        }

        // PID output is already conditioned; joystick shaping would distort it.
        drive.driveRaw(forward, strafe, turn);
    }

    /** Power cap in (0, 1] for this command, read live so Dashboard changes apply immediately. */
    private static double maxTranslationPower() {
        double max = Math.abs(Constants.MAX_MOTOR_POWER);
        return (max > 0.0 && max <= 1.0) ? max : 1.0;
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        if (isPassThrough() && !interrupted) {
            return; // keep moving: the next move command takes over on the next loop
        }
        drive.stop(); // Always stop motors immediately.
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }
}
