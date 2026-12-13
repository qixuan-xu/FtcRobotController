package org.firstinspires.ftc.teamcode.command;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.junit.Test;

public class MoveArcCommandTest {
    @Test
    public void quarterCircleUsesCounterclockwiseSweepInRightPositiveCoordinates() {
        MoveArcCommand.CircularArc arc = new MoveArcCommand.CircularArc(0, 0, 12, -12, 90);
        assertEquals(6 * Math.PI, arc.length, 1e-9);
        MoveArcCommand.ArcSample middle = arc.sample(arc.length / 2);
        assertEquals(12 / Math.sqrt(2), middle.x, 1e-9);
        assertEquals(-12 + 12 / Math.sqrt(2), middle.y, 1e-9);
        assertEquals(arc.length / 2, arc.project(middle.x, middle.y, 0), 1e-9);
        assertEquals(12, arc.sample(arc.length).x, 1e-9);
        assertEquals(-12, arc.sample(arc.length).y, 1e-9);
    }

    @Test
    public void clockwiseProjectionRemainsContinuousPastHalfTurn() {
        MoveArcCommand.CircularArc arc = new MoveArcCommand.CircularArc(6, -3, 18, 9, -270);
        double progress = 0;
        for (int i = 0; i <= 12; i++) {
            double distance = arc.length * i / 12.0;
            MoveArcCommand.ArcSample point = arc.sample(distance);
            progress = arc.project(point.x, point.y, progress);
            assertEquals(distance, progress, 1e-9);
        }
        assertEquals(18, arc.sample(progress).x, 1e-9);
        assertEquals(9, arc.sample(progress).y, 1e-9);
    }

    @Test
    public void followsArcWhileTurningOppositeTheBendAndRespectingCruiseSpeed() {
        SimulatedDrive drive = new SimulatedDrive();
        Odometry odo = zeroOdometry();
        long[] clock = {0L};
        double speed = 12.0;
        MoveArcCommand command = new MoveArcCommand(drive, odo, 0, 0, 24, -24,
                90, -80, speed, 8000, () -> clock[0]);
        MoveArcCommand.CircularArc arc = new MoveArcCommand.CircularArc(0, 0, 24, -24, 90);
        command.initialize();

        double x = 0;
        double y = 0;
        double heading = 0;
        double vx = 0;
        double vy = 0;
        boolean turnedInMotion = false;
        double maxCrossTrackError = 0;
        double maxTargetSpeed = 0;
        for (int i = 0; i < 430 && !command.isFinished(); i++) {
            double dt = 0.02;
            clock[0] += 20_000_000L;
            command.execute();

            vx += (drive.x * 45 - vx) * 0.25;
            vy += (drive.y * 45 - vy) * 0.25;
            x += vx * dt;
            y += vy * dt;
            heading += drive.turn * 150 * dt;
            odo.setPosition(x, y, Math.toRadians(heading));

            double distance = (double) command.getDiagnostics().get("arc progress (in)");
            MoveArcCommand.ArcSample nearest = arc.sample(arc.project(x, y, distance));
            maxCrossTrackError = Math.max(maxCrossTrackError, Math.hypot(nearest.x - x, nearest.y - y));
            maxTargetSpeed = Math.max(maxTargetSpeed,
                    (double) command.getDiagnostics().get("arc target speed (in/s)"));
            turnedInMotion |= heading < -15 && distance > 4 && distance < arc.length - 4;
        }

        assertEquals("final pose (" + x + ", " + y + ", " + heading + ") " + command.getDiagnostics(),
                CommandResult.SUCCEEDED, command.getResult());
        assertTrue("chassis should turn clockwise during a counterclockwise arc", turnedInMotion);
        assertTrue("robot leaves the intended curve: " + maxCrossTrackError, maxCrossTrackError < 1.2);
        assertEquals(speed, maxTargetSpeed, 1e-9);
        assertEquals(24, x, 0.5);
        assertEquals(-24, y, 0.5);
        assertEquals(-80, heading, 2.0);
    }

    @Test
    public void stopsOnTimeout() {
        SimulatedDrive drive = new SimulatedDrive();
        long[] clock = {0L};
        MoveArcCommand command = new MoveArcCommand(drive, zeroOdometry(), 0, 0, 12, -12,
                90, 90, 10, 100, () -> clock[0]);
        command.initialize();
        clock[0] = 20_000_000L;
        command.execute();
        assertTrue(drive.x > 0);
        clock[0] = 100_000_000L;
        command.execute();
        assertEquals(CommandResult.TIMED_OUT, command.getResult());
        assertEquals(0, drive.x, 0);
        assertEquals(0, drive.y, 0);
        assertEquals(0, drive.turn, 0);
    }

    private static Odometry zeroOdometry() {
        return new Odometry(new Encoder(() -> 0, 1), new Encoder(() -> 0, 1), () -> 0.0);
    }

    private static final class SimulatedDrive extends DriveSubsystem {
        double x;
        double y;
        double turn;

        SimulatedDrive() {
            super((TeleOpController) null);
        }

        @Override
        public double[] driveFieldCentricRaw(double x, double y, double turn, double headingRad) {
            this.x = x;
            this.y = y;
            this.turn = turn;
            return new double[0];
        }

        @Override
        public void stop() {
            x = 0;
            y = 0;
            turn = 0;
        }
    }
}
