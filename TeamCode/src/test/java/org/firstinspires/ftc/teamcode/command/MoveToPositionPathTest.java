package org.firstinspires.ftc.teamcode.command;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.control.TeleOpController;
import org.firstinspires.ftc.teamcode.hardware.DriveMath;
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
        assertEquals("saturated: the strongest wheel runs at full power", 1.0, maxWheel(), 1e-6);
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
    public void maxMotorPowerAlsoCapsTurning() {
        double old = Constants.MAX_MOTOR_POWER;
        try {
            Constants.MAX_MOTOR_POWER = 0.5;

            // Pure turn in place: heading PID saturates at 1.0 but must be held to 0.5.
            MoveToPositionCommand turnOnly = new MoveToPositionCommand(
                    drive, odometry, 0.0, 0.0, 90.0, 0);
            turnOnly.initialize();
            turnOnly.execute();
            assertEquals(0.5, Math.abs(controller.turn), 1e-6);

            // Driving and turning together: no wheel may exceed the cap either.
            MoveToPositionCommand driveAndTurn = new MoveToPositionCommand(
                    drive, odometry, 30.0, 10.0, 90.0, 0);
            driveAndTurn.initialize();
            driveAndTurn.execute();
            double[] wheels = DriveMath.mecanum(controller.forward, controller.strafe, controller.turn);
            for (double wheel : wheels) {
                assertTrue("wheel power " + wheel, Math.abs(wheel) <= 0.5 + 1e-9);
            }
            assertEquals(3.0, controller.forward / controller.strafe, 1e-6); // still aimed at target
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
        assertEquals(controller.forward, controller.strafe, 1e-9);   // straight at 45°
        assertTrue(controller.forward > 0.0);
        assertEquals("no braking: full power", 1.0, maxWheel(), 1e-6);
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
    public void timedOutPassThroughStopsTheMotors() {
        long[] nowNanos = {0L};
        MoveToPositionCommand pass = new MoveToPositionCommand(
                drive, odometry, 20.0, 0.0, 0.0, 1, () -> nowNanos[0]).passThrough(6.0);
        pass.initialize();

        nowNanos[0] = 1_000_000L;
        pass.execute();
        pass.end(false);

        assertEquals(CommandResult.TIMED_OUT, pass.getResult());
        assertEquals(1, controller.stops);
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

    /** Largest wheel power the last command produced. */
    private double maxWheel() {
        double max = 0.0;
        for (double wheel : DriveMath.mecanum(controller.forward, controller.strafe, controller.turn)) {
            max = Math.max(max, Math.abs(wheel));
        }
        return max;
    }

    private static final class CapturingController extends TeleOpController {
        int rawCalls;
        int stops;
        double forward;
        double strafe;
        double turn;

        CapturingController() {
            super(0.0, 1.0);
        }

        @Override
        public double[] updateRaw(double forward, double strafe, double turn) {
            rawCalls++;
            this.forward = forward;
            this.strafe = strafe;
            this.turn = turn;
            return super.updateRaw(forward, strafe, turn);
        }

        @Override
        public void stop() {
            stops++;
            super.stop();
        }
    }
}
