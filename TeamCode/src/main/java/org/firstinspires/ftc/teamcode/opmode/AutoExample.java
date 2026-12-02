package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.InstantCommand;
import org.firstinspires.ftc.teamcode.command.Move;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.command.WaitCommand;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.DashboardField;

/**
 * Example autonomous demonstrating the command framework with encoder odometry + IMU.
 *
 * <p>Drives a small square using {@link SequentialCommandGroup}: pose targets are tracked
 * by {@link Odometry} (dead-wheel pods) with heading fused from the {@link RobotIMU}.
 * Use this as a template — swap in your own command sequence.
 */
@Autonomous(name = "Auto Example", group = "Auto")
public class AutoExample extends LinearOpMode {

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        drive.setSlewEnabled(false); // harmless compatibility setting; auto commands use raw drive
        Odometry odometry = new Odometry(hardwareMap);
        RobotIMU imu = new RobotIMU(hardwareMap);
        odometry.setIMU(imu); // drift-free heading, pods for position

        Move move = new Move(drive);
        CommandScheduler scheduler = new CommandScheduler();
        scheduler.register(odometry); // pose updates every loop, even during waits
        DashboardField field = new DashboardField();

        Command routine = new SequentialCommandGroup(
                move.moveToPosition(odometry, 24, 0, 0, 3000),    // forward 24"
                new WaitCommand(0.3),
                move.moveToPosition(odometry, 24, 24, 90, 3000),  // right 24" while turning to 90°
                new WaitCommand(0.3),
                move.moveToPosition(odometry, 0, 24, 90, 3000),   // back 24"
                new WaitCommand(0.3),
                move.moveToPosition(odometry, 0, 0, 0, 3000),     // left 24" home, turn back to 0°
                new InstantCommand(() -> telemetry.addLine("Routine complete"))
        );

        telemetry.addLine("Auto ready. Press ▶ START.");
        telemetry.update();

        waitForStart();
        imu.reset();
        odometry.resetPosition();
        scheduler.schedule(routine);

        while (opModeIsActive() && scheduler.isScheduled(routine)) {
            scheduler.run();
            field.draw(odometry); // visualize the path on the dashboard
            telemetry.addData("pose", "x %.1f  y %.1f  h %.1f",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDegrees());
            telemetry.update();
        }

        drive.stop();
    }
}
