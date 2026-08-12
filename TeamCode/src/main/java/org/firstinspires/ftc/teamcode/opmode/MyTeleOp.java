package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;

/**
 * 手动驾驶模板 —— 复制这个开始写你自己的 TeleOp。
 *
 * <p>结构永远是三段：① 初始化 → ② waitForStart() 等开始 → ③ while 主循环。
 * 想用命令框架 / 按键触发机构，参考 {@link FieldCentricTeleOp}。
 */
@TeleOp(name = "My TeleOp", group = "Template")
public class MyTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {
        // ① 初始化：建对象、抓硬件（按 INIT 后跑这里）
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        // TODO: 在这里 new 你的其它机构 / 传感器

        telemetry.addLine("准备好了，按 ▶ START");
        telemetry.update();

        // ② 停在这里等你按 ▶
        waitForStart();

        // ③ 主循环：一直跑到你按停止
        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y; // 摇杆上推是负值，取反
            double strafe  =  gamepad1.left_stick_x;
            double turn    = -gamepad1.right_stick_x; // 底盘约定逆时针为正
            drive.drive(forward, strafe, turn);

            // TODO: 在这里读别的按键、控制机构，例如：
            //   if (gamepad1.a) arm.up();

            telemetry.addData("操作", "左摇杆移动，右摇杆转向");
            telemetry.update();
        }

        // 停止后关掉电机
        drive.stop();
    }
}
