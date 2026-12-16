package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.input.Controls;
import org.firstinspires.ftc.teamcode.input.Toggle;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystemForPrimeRobot;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;

@TeleOp(name = "My TeleOp For Harry's Robot", group = "Template")
public class MyTeleOpForHarrysRobot extends LinearOpMode {
    @Override
    public void runOpMode() {
        // ① 初始化：建对象、抓硬件
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        IntakeSubsystemForPrimeRobot intake = new IntakeSubsystemForPrimeRobot(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        String webcamName = AprilTagVision.DEFAULT_WEBCAM_NAME;
        AprilTagVision vision = hardwareMap.tryGet(WebcamName.class, webcamName) == null
                ? null : new AprilTagVision(hardwareMap, webcamName);
        LoopDiagnostics loop = new LoopDiagnostics();
        try {
            telemetry.addLine("准备好了，按 ▶ START");
            if (vision == null) {
                telemetry.addData("Camera", "未配置 %s，AprilTag 已停用", webcamName);
            }
            // 按键说明只在 INIT 显示，比赛时屏幕短一点
            telemetry.addLine("左摇杆移动，右摇杆转向");
            telemetry.addLine("按住 Y 进球，按住 B 吐球");
            telemetry.addLine("RB 开/关发射");
            telemetry.update();
            Controls controls = new Controls(gamepad1, gamepad2);
            Toggle shooterOn = new Toggle(false); // RB 按一下切换：转 / 不转
            // ② 停在这里等你按 ▶
            waitForStart();
            if (isStopRequested()) {
                return;
            }

            // ③ 主循环：一直跑到你按停止
            while (opModeIsActive()) {
                controls.update();
                //NOTE 移动
                loop.begin();
                drive.drive(controls.forward(), controls.strafe(), controls.turn());


                //NOTE A进球，B吐球
                if (controls.intakeIn()) {
                    intake.intake();
                } else if (controls.intakeOut()) {
                    intake.outtake();
                }else{
                    intake.stop();
                }

                //NOTE RB 按一下开始转，再按一下停（停的时候刹车）
                boolean shooterRequested = shooterOn.update(controls.shooterToggle());
                if (shooterRequested) {
                    shooter.startShooter();
                } else {
                    shooter.brake();
                }

                telemetry.addLine("鸡你太美");
                telemetry.addData("Shooter (RB 切换)", shooterRequested ? "ON 转" : "OFF 刹车");
                telemetry.addData("Shooter RPM", "%.0f", shooter.getRpm());
                telemetry.addData("Shooter", shooter.isReady() ? "READY" : "NOT READY");
                if (vision != null) {
                    telemetry.addData("Camera", vision.getCameraState());
                    telemetry.addData("Tags found", vision.getDetections().size());
                }
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            shooter.stop();
            drive.stop();
            intake.stop();
            if (vision != null) {
                vision.close();
            }
        }
    }
}
