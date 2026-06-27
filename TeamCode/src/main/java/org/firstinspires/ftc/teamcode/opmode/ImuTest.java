package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.sensor.RobotIMU;

/**
 * 标定：IMU 航向 / 安装方向。
 *
 * <p>转动机器人，观察 heading：<b>逆时针 (CCW) 转应使 heading 增大</b>。
 * 如果方向不对或数值乱跳，去 Constants 修 {@code IMU_LOGO_DIRECTION} / {@code IMU_USB_DIRECTION}
 * 让它们匹配 Hub 的实际安装方向。按 A 把当前朝向重置为 0。
 */
@TeleOp(name = "Calib: IMU", group = "Calibration")
public class ImuTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotIMU imu = new RobotIMU(hardwareMap);

        telemetry.addLine("转动机器人观察 heading。逆时针应增大。A=归零。");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) {
                imu.reset();
            }
            telemetry.addData("heading", "%.1f deg  (%.3f rad)",
                    imu.getHeadingDegrees(), imu.getHeadingRadians());
            telemetry.addLine("CCW(逆时针) 转 → heading 应增大");
            telemetry.update();
        }
    }
}
