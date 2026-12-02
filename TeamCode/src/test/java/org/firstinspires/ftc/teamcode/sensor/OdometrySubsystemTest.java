package org.firstinspires.ftc.teamcode.sensor;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.MoveToPositionCommand;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.command.WaitCommand;
import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.junit.Test;

/** Odometry as a scheduler subsystem: updated once per loop, never twice, never forgotten. */
public class OdometrySubsystemTest {
    private static final double EPSILON = 1e-9;

    private final MutableTicks left = new MutableTicks();
    private final MutableTicks right = new MutableTicks();
    private final MutableTicks back = new MutableTicks();
    private final Odometry odometry = new Odometry(
            new Encoder(left, 1.0), new Encoder(right, 1.0), new Encoder(back, 1.0));
    private final DriveSubsystem drive = new DriveSubsystem(new TeleOpController(0.0, 1.0));

    @Test
    public void registeredOdometryUpdatesEveryLoopWithoutAnyCommand() {
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.register(odometry);

        left.value = 5;
        right.value = 5;
        scheduler.run();

        assertEquals(5.0, odometry.getX(), EPSILON);
        assertEquals(1, odometry.getUpdateCount());
    }

    @Test
    public void registeredOdometryKeepsUpdatingDuringWaits() {
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.register(odometry);
        scheduler.schedule(new SequentialCommandGroup(new WaitCommand(60.0)));

        back.value = 3; // robot pushed sideways while the routine is waiting
        scheduler.run();

        assertEquals(3.0, odometry.getY(), EPSILON);
    }

    @Test
    public void moveCommandDoesNotUpdateRegisteredOdometryASecondTime() {
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.register(odometry);
        scheduler.schedule(new MoveToPositionCommand(drive, odometry, 10.0, 0.0, 0.0, 0));

        for (int i = 0; i < 5; i++) {
            scheduler.run();
        }

        assertEquals("exactly one update per loop", 5, odometry.getUpdateCount());
    }

    @Test
    public void moveCommandStillUpdatesOdometryIfTheOpModeForgotToRegisterIt() {
        CommandScheduler scheduler = new CommandScheduler(); // odometry NOT registered
        scheduler.schedule(new MoveToPositionCommand(drive, odometry, 10.0, 0.0, 0.0, 0));

        for (int i = 0; i < 5; i++) {
            scheduler.run();
        }

        assertEquals(5, odometry.getUpdateCount());
    }

    @Test
    public void laterMoveInASequenceAlsoAvoidsDoubleUpdates() {
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.register(odometry);
        scheduler.schedule(new SequentialCommandGroup(
                new WaitCommand(0.0),
                new MoveToPositionCommand(drive, odometry, 10.0, 0.0, 0.0, 0)));

        for (int i = 0; i < 6; i++) {
            scheduler.run();
        }

        assertEquals(6, odometry.getUpdateCount());
    }

    private static final class MutableTicks implements Encoder.TickSource {
        int value;

        @Override
        public int getTicks() {
            return value;
        }
    }
}
