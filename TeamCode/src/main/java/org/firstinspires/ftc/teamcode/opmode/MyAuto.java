package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.command.Command;
import org.firstinspires.ftc.teamcode.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.command.Move;
import org.firstinspires.ftc.teamcode.command.SequentialCommandGroup;
import org.firstinspires.ftc.teamcode.command.WaitCommand;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.utils.TelemetryPadding;

/**
 * 自动模板 —— 复制这个开始写你自己的 Autonomous。
 *
 * <p>思路：把动作做成命令，用 {@link SequentialCommandGroup} 串起来，交给 scheduler 跑。
 * 坐标单位 inch、角度单位度；开局位置是 (0, 0, 0)。
 */
@Autonomous(name = "My Auto", group = "Template")
public class MyAuto extends LinearOpMode {
    private static final String ONBOARD_IMU_NAME = "imu";

    @Override
    public void runOpMode() {
        // ① 初始化
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        LoopDiagnostics loop = new LoopDiagnostics();
        TelemetryPadding padding = new TelemetryPadding();
        CommandScheduler scheduler = new CommandScheduler();
        try {
            drive.setSlewEnabled(false);              // 可省略：自动命令已走 raw drive
            RobotIMU onboardImu;
            try {
                onboardImu = new RobotIMU(hardwareMap, ONBOARD_IMU_NAME);
            } catch (IllegalArgumentException | IllegalStateException error) {
                telemetry.addData("Control Hub IMU", error.getMessage());
                telemetry.update();
                waitForStart();
                return;
            }
            Odometry odo = Odometry.withDriveEncoderFallback(hardwareMap, onboardImu::getHeadingRadians);
            Move move = new Move(drive);

            // 你的动作序列（TODO: 改成你要走的点 / 加机构动作）
            Command routine = new SequentialCommandGroup(
                    move.moveToPositionWithLoopOdometry(
                            odo, 16.5, 0.1, 0, 3000),
                    new WaitCommand(1),
                    move.moveToPositionWithLoopOdometry(
                            odo, 8.6, -9.9, 90, 3000),
                    move.moveToPositionWithLoopOdometry(
                            odo, 0.6, -20.3, 90, 3000),
                    new WaitCommand(1),
                    move.moveToPositionWithLoopOdometry(
                            odo, 0.3, -47.8, 90, 3000),
                    move.moveToPositionWithLoopOdometry(
                            odo, 92.2, -30.4, 135, 3000),
                    move.moveToPositionWithLoopOdometry(
                            odo, 116.2, -1.8, -180, 3000),
                    new WaitCommand(1),
                    move.moveToPositionWithLoopOdometry(
                            odo, 111.7, -11.4, 0, 3000),
                    move.moveToPositionWithLoopOdometry(
                            odo, 121.2, -11.6, 0, 3000),
                    move.moveToPositionWithLoopOdometry(
                            odo, 116.3, -1.4, -180, 3000),
                    new WaitCommand(1)
            );

            // ② INIT 期间可看航向和编码器位置，START 时重新归零。
            while (opModeInInit()) {
                odo.updatePosition();
                telemetry.addData("航向", "板载 IMU (%s) %.1f deg",
                        ONBOARD_IMU_NAME, odo.getHeadingDegrees());
                telemetry.addData("位置来源", odo.usesDriveEncoders() ? "驱动轮编码器" : "两个定位轮");
                telemetry.addData("位置", "x %.1f  y %.1f in", odo.getX(), odo.getY());
                telemetry.update();
                sleep(50);
            }
            if (isStopRequested()) {
                return;
            }
            odo.resetPosition();

            // ③ 跑序列，跑完自动退出
            scheduler.schedule(routine);
            while (opModeIsActive() && scheduler.isScheduled(routine)) {
                loop.begin();
                odo.updatePosition();
                scheduler.run();                      // 每循环必须调一次
                telemetry.addLine("有啥不对的别自己改代码 找Allen去");
                telemetry.addData("位置", "x %.1f  y %.1f  h %.1f",
                        odo.getX(), odo.getY(), odo.getHeadingDegrees());
                loop.addTo(telemetry);
                // 诊断的行数每一步都不一样：放最下面并补齐
                padding.pad(telemetry, LoopDiagnostics.addCommand(telemetry, "auto ", routine));
                telemetry.update();
            }

            scheduler.cancelAll();
            LoopDiagnostics.addCommand(telemetry, "auto ", routine);
            telemetry.update();
        } finally {
            try {
                scheduler.cancelAll();
            } finally {
                drive.stop();
            }
        }
    }
}
