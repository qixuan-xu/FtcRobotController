package org.firstinspires.ftc.teamcode.command;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.sensor.Encoder;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.Test;

/** MoveToPositionCommand drives straight at the target, and pass-through points never brake. */
public class MoveToPositionPathTest {
    private static final double EPSILON = 1e-9;

    private final CapturingController controller = new CapturingController();
    private final DriveSubsystem drive = new DriveSubsystem(controller);
    private final Odometry odometry = new Odometry(
            new Encoder(() -> 0, 1.0), new Encoder(() -> 0, 1.0), new Encoder(() -> 0, 1.0));

    @Test
    public void saturatedCommandKeepsTheDirectionToTheTarget() {
        // Target is twice as far forward as it is to the right. Clamping X and Y separately
        // would give (1, 1) — a 45° detour. The command must point straight at the target.
        MoveToPositionCommand command = new MoveToPositionCommand(
                drive, odometry, 40.0, 20.0, MoveToPositionCommand.KEEP_HEADING, 0);

        command.initialize();
        command.execute();

        assertEquals(2.0, controller.forward / controller.strafe, 1e-6);
        assertEquals(1.0, Math.hypot(controller.forward, controller.strafe), 1e-6);
    }

    @Test
    public void maxMotorPowerCapsTheTranslationSpeed() {
        double old = Constants.MAX_MOTOR_POWER;
        try {
            Constants.MAX_MOTOR_POWER = 0.5;
            MoveToPositionCommand command = new MoveToPositionCommand(
                    drive, odometry, 0.0, -30.0, MoveToPositionCommand.KEEP_HEADING, 0);

            command.initialize();
            command.execute();

            assertEquals(0.0, controller.forward, EPSILON);
            assertEquals(-0.5, controller.strafe, 1e-6);
        } finally {
            Constants.MAX_MOTOR_POWER = old;
        }
    }

    @Test
    public void passThroughDrivesAtFullSpeedStraightAtTheTarget() {
        MoveToPositionCommand command = new MoveToPositionCommand(
                drive, odometry, 10.0, 10.0, MoveToPositionCommand.KEEP_HEADING, 0)
                .passThrough(6.0);

        command.initialize();
        command.execute();

        assertFalse(command.isFinished());
        assertEquals(Math.sqrt(0.5), controller.forward, 1e-6);
        assertEquals(Math.sqrt(0.5), controller.strafe, 1e-6);
    }

    @Test
    public void passThroughFinishesInsideTheRadiusWithoutSettlingOrHeading() {
        // 5" away (inside a 6" radius) and 90° off the requested heading: still done.
        MoveToPositionCommand command = new MoveToPositionCommand(
                drive, odometry, 5.0, 0.0, 90.0, 0).passThrough(6.0);

        command.initialize();
        command.execute();

        assertTrue(command.isFinished());
        assertEquals("finishing must not send a new (braking) command", 0, controller.rawCalls);
    }

    @Test
    public void passThroughKeepsTheMotorsRunningOnlyWhenItFinishesNormally() {
        MoveToPositionCommand pass = new MoveToPositionCommand(
                drive, odometry, 5.0, 0.0, 0.0, 0).passThrough(6.0);

        pass.end(false);
        assertEquals(0, controller.stops);

        pass.end(true);
        assertEquals("an interrupted pass-through must still stop", 1, controller.stops);
    }

    @Test
    public void stopPointStillStopsWhenItFinishes() {
        MoveToPositionCommand stop = new MoveToPositionCommand(drive, odometry, 5.0, 0.0, 0.0, 0);

        stop.end(false);

        assertEquals(1, controller.stops);
    }

    @Test
    public void passThroughRadiusMustBePositive() {
        MoveToPositionCommand command = new MoveToPositionCommand(drive, odometry, 5, 0, 0, 0);
        for (double bad : new double[]{0.0, -1.0, Double.NaN}) {
            try {
                command.passThrough(bad);
                fail("radius " + bad + " should be rejected");
            } catch (IllegalArgumentException expected) {
                // ok
            }
        }
    }

    private static final class CapturingController extends TeleOpController {
        int rawCalls;
        int stops;
        double forward;
        double strafe;

        CapturingController() {
            super(0.0, 1.0);
        }

        @Override
        public double[] updateRaw(double forward, double strafe, double turn) {
            rawCalls++;
            this.forward = forward;
            this.strafe = strafe;
            return super.updateRaw(forward, strafe, turn);
        }

        @Override
        public void stop() {
            stops++;
            super.stop();
        }
    }
}
