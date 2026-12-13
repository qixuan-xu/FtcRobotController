package org.firstinspires.ftc.teamcode.command;

import java.util.Collections;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.concurrent.TimeUnit;
import java.util.function.LongSupplier;

import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.Subsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/** Follows a circular arc with X-forward/Y-right odometry and independent, CCW-positive yaw. */
public final class MoveArcCommand implements Command {
    private static final double ACCELERATION = 28.0; // in/s²
    private static final double POSITION_TO_SPEED = 3.5; // 1/s
    private static final double NOMINAL_FREE_SPEED = 45.0; // in/s, feedforward estimate
    private static final double VELOCITY_FILTER_SECONDS = 0.08;
    private static final double MAX_TURN_POWER = 0.55;
    private static final double END_APPROACH_INCHES = 0.25;
    private static final double END_SPEED_TOLERANCE = 2.0; // in/s

    private final DriveSubsystem drive;
    private final Odometry odometry;
    private final CircularArc arc;
    private final double targetHeading;
    private final double cruiseSpeed;
    private final long timeoutNanos;
    private final LongSupplier clock;
    private final PID velocityX = createVelocityController();
    private final PID velocityY = createVelocityController();
    // The reference changes every loop, so use gains for continuous yaw tracking.
    private final PID headingPid = new PID(0.025, 0.0, 0.0015);

    private CommandResult result = CommandResult.RUNNING;
    private long startedAt;
    private long lastSampleAt;
    private long settledAt;
    private double lastX;
    private double lastY;
    private double measuredVx;
    private double measuredVy;
    private double startHeading;
    private double headingChange;
    private double desiredHeading;
    private double progress;
    private double speedLimit;
    private double desiredSpeed;
    private boolean approachingEnd;
    private boolean settling;

    MoveArcCommand(DriveSubsystem drive, Odometry odometry, double startX, double startY,
                   double endX, double endY, double sweepDegrees, double targetHeading,
                   double cruiseSpeed, long timeoutMs, LongSupplier clock) {
        this.drive = Objects.requireNonNull(drive, "drive");
        this.odometry = Objects.requireNonNull(odometry, "odometry");
        this.clock = Objects.requireNonNull(clock, "clock");
        this.arc = new CircularArc(startX, startY, endX, endY, sweepDegrees);
        if (!Double.isFinite(targetHeading) || !Double.isFinite(cruiseSpeed)
                || cruiseSpeed <= 0.0 || timeoutMs < 0) {
            throw new IllegalArgumentException("Arc requires a finite heading, positive speed and nonnegative timeout");
        }
        this.targetHeading = MathUtils.normalizeAngle(targetHeading);
        this.cruiseSpeed = Math.min(cruiseSpeed, Math.sqrt(ACCELERATION * arc.radius));
        this.timeoutNanos = TimeUnit.MILLISECONDS.toNanos(timeoutMs);
    }

    @Override
    public void initialize() {
        velocityX.reset();
        velocityY.reset();
        headingPid.reset();
        startedAt = clock.getAsLong();
        lastSampleAt = startedAt;
        lastX = odometry.getX();
        lastY = odometry.getY();
        measuredVx = 0.0;
        measuredVy = 0.0;
        progress = 0.0;
        speedLimit = 0.0;
        desiredSpeed = 0.0;
        startHeading = odometry.getHeadingDegrees();
        headingChange = MathUtils.normalizeAngle(targetHeading - startHeading);
        desiredHeading = startHeading;
        approachingEnd = false;
        settling = false;
        result = CommandResult.RUNNING;
    }

    @Override
    public void execute() {
        if (isFinished()) return;

        long now = clock.getAsLong();
        if (timeoutNanos > 0 && now - startedAt >= timeoutNanos) {
            result = CommandResult.TIMED_OUT;
            drive.stop();
            return;
        }

        double x = odometry.getX();
        double y = odometry.getY();
        double dt = (now - lastSampleAt) * 1e-9;
        if (dt <= 0.0) return;
        sampleVelocity(now, dt, x, y);

        // Look at the closest point around the last measured phase, including arcs over 180°.
        progress = arc.project(x, y, progress);
        double remaining = arc.length - progress;
        approachingEnd |= remaining <= Math.min(END_APPROACH_INCHES, arc.length / 4.0);
        desiredHeading = approachingEnd ? targetHeading : startHeading + headingChange * progress / arc.length;
        double headingError = MathUtils.normalizeAngle(desiredHeading - odometry.getHeadingDegrees());

        double endErrorX = arc.endX - x;
        double endErrorY = arc.endY - y;
        double endError = Math.hypot(endErrorX, endErrorY);
        boolean atEnd = approachingEnd && endError < Constants.POSITION_TOLERANCE;
        boolean withinTolerance = atEnd && Math.abs(headingError) < Constants.HEADING_TOLERANCE
                && Math.hypot(measuredVx, measuredVy) < END_SPEED_TOLERANCE;

        if (withinTolerance) {
            if (!settling) settledAt = now;
            settling = true;
            if (now - settledAt >= TimeUnit.MILLISECONDS.toNanos(Constants.POSITION_SETTLING_MS)) {
                result = CommandResult.SUCCEEDED;
                drive.stop();
                return;
            }
        } else {
            settling = false;
        }

        // The velocity loop uses inches per second measured by odometry. Allow time for
        // acceleration from rest and reduce target velocity as the end gets closer.
        speedLimit = Math.min(cruiseSpeed, speedLimit + ACCELERATION * dt);
        double desiredVx;
        double desiredVy;
        if (approachingEnd) {
            desiredVx = atEnd ? 0.0 : endErrorX * POSITION_TO_SPEED;
            desiredVy = atEnd ? 0.0 : endErrorY * POSITION_TO_SPEED;
        } else {
            ArcSample sample = arc.sample(progress);
            double tangentSpeed = Math.min(speedLimit, Math.sqrt(2.0 * ACCELERATION * remaining));
            desiredVx = sample.tangentX * tangentSpeed + (sample.x - x) * POSITION_TO_SPEED;
            desiredVy = sample.tangentY * tangentSpeed + (sample.y - y) * POSITION_TO_SPEED;
        }

        double requestedSpeed = Math.hypot(desiredVx, desiredVy);
        double limit = Math.min(speedLimit, Math.sqrt(2.0 * ACCELERATION
                * (approachingEnd ? endError : remaining)));
        double scale = requestedSpeed > limit ? limit / requestedSpeed : 1.0;
        desiredVx *= scale;
        desiredVy *= scale;
        desiredSpeed = requestedSpeed * scale;

        double fieldPowerX = desiredVx / NOMINAL_FREE_SPEED + velocityX.update(desiredVx, measuredVx, dt);
        double fieldPowerY = desiredVy / NOMINAL_FREE_SPEED + velocityY.update(desiredVy, measuredVy, dt);
        double turn = headingPid.update(headingError, 0.0, dt);
        drive.driveFieldCentricRaw(MathUtils.clampAbs(fieldPowerX, 1.0),
                MathUtils.clampAbs(fieldPowerY, 1.0), MathUtils.clampAbs(turn, MAX_TURN_POWER),
                odometry.getHeading());
    }

    private void sampleVelocity(long now, double dt, double x, double y) {
        double weight = dt / (VELOCITY_FILTER_SECONDS + dt);
        measuredVx += weight * ((x - lastX) / dt - measuredVx);
        measuredVy += weight * ((y - lastY) / dt - measuredVy);
        lastSampleAt = now;
        lastX = x;
        lastY = y;
    }

    private static PID createVelocityController() {
        PID controller = new PID(0.018, 0.025, 0.0);
        controller.setIntegralLimits(-10.0, 10.0);
        return controller;
    }

    @Override
    public CommandResult getResult() {
        return result;
    }

    @Override
    public boolean isFinished() {
        return result != CommandResult.RUNNING;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && !isFinished()) result = CommandResult.INTERRUPTED;
        drive.stop();
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return Collections.singleton(drive);
    }

    @Override
    public Map<String, Object> getDiagnostics() {
        Map<String, Object> values = Command.super.getDiagnostics();
        values.put("arc progress (in)", progress);
        values.put("arc length (in)", arc.length);
        values.put("arc target speed (in/s)", desiredSpeed);
        values.put("arc measured speed (in/s)", Math.hypot(measuredVx, measuredVy));
        values.put("arc target heading (deg)", desiredHeading);
        return values;
    }

    static final class CircularArc {
        final double endX;
        final double endY;
        final double radius;
        final double length;
        private final double centerX;
        private final double centerY;
        private final double startRadiusX;
        private final double startRadiusY;
        private final double direction;

        CircularArc(double startX, double startY, double endX, double endY, double sweepDegrees) {
            double dx = endX - startX;
            double dy = endY - startY;
            double chord = Math.hypot(dx, dy);
            double sweep = Math.toRadians(sweepDegrees);
            double angle = Math.abs(sweepDegrees);
            if (!Double.isFinite(chord) || chord < 0.01
                    || !Double.isFinite(angle) || angle < 1.0 || angle > 350.0) {
                throw new IllegalArgumentException("Arc requires distinct endpoints and 1–350 degrees of sweep");
            }
            this.endX = endX;
            this.endY = endY;
            this.direction = Math.signum(sweep);
            double centerOffset = 0.5 / Math.tan(sweep / 2.0);
            centerX = startX + dx * 0.5 + dy * centerOffset;
            centerY = startY + dy * 0.5 - dx * centerOffset;
            startRadiusX = startX - centerX;
            startRadiusY = startY - centerY;
            radius = Math.hypot(startRadiusX, startRadiusY);
            length = radius * Math.abs(sweep);
        }

        ArcSample sample(double distance) {
            double angle = direction * distance / radius;
            double cos = Math.cos(angle);
            double sin = Math.sin(angle);
            double radialX = startRadiusX * cos + startRadiusY * sin;
            double radialY = startRadiusY * cos - startRadiusX * sin;
            return new ArcSample(centerX + radialX, centerY + radialY,
                    direction * radialY / radius, -direction * radialX / radius);
        }

        double project(double x, double y, double previousDistance) {
            double radialX = x - centerX;
            double radialY = y - centerY;
            if (Math.hypot(radialX, radialY) < 1e-6) return previousDistance;
            double cross = startRadiusY * radialX - startRadiusX * radialY;
            double dot = startRadiusX * radialX + startRadiusY * radialY;
            double angle = direction * Math.atan2(cross, dot);
            double revolution = 2.0 * Math.PI;
            angle += revolution * Math.rint((previousDistance / radius - angle) / revolution);
            return MathUtils.clamp(angle * radius, 0.0, length);
        }
    }

    static final class ArcSample {
        final double x;
        final double y;
        final double tangentX;
        final double tangentY;

        ArcSample(double x, double y, double tangentX, double tangentY) {
            this.x = x;
            this.y = y;
            this.tangentX = tangentX;
            this.tangentY = tangentY;
        }
    }
}
