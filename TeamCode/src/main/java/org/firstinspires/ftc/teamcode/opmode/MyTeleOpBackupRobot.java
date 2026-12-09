package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.input.Controls;
import org.firstinspires.ftc.teamcode.subsystem.BackupServoSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;

@TeleOp(name = "My TeleOp For Backup Robot", group = "Template")
public class MyTeleOpBackupRobot extends LinearOpMode {
    @Override
    public void runOpMode() {
        // ① 初始化：建对象、抓硬件
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        BackupServoSubsystem servo = new BackupServoSubsystem(hardwareMap);
        String webcamName = AprilTagVision.DEFAULT_WEBCAM_NAME;
        AprilTagVision vision = hardwareMap.tryGet(WebcamName.class, webcamName) == null
                ? null : new AprilTagVision(hardwareMap, webcamName);
        LoopDiagnostics loop = new LoopDiagnostics();
        try {
            telemetry.addLine("准备好了，按 ▶ START");
            if (vision == null) {
                telemetry.addData("Camera", "未配置 %s，AprilTag 已停用", webcamName);
            }
            if (!servo.isConnected()) {
                telemetry.addData("Servo", "未配置 %s，舵机已停用", Constants.BACKUP_SERVO_NAME);
            }
            telemetry.update();
            Controls controls = new Controls(gamepad1, gamepad2);
            // ② 停在这里等你按 ▶
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            servo.rest();   // 开场先到收起位（INIT 阶段不动舵机）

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

                //note 回头做： Y投球

                boolean shooterRequested = controls.shooter();
                if (shooterRequested) {
                    shooter.startShooter();
                }else{
                    shooter.stop();
                }

                //NOTE A 切换舵机 收起/展开
                if (controls.servoToggle()) {
                    servo.toggle();
                }
                servo.periodic();   // 每圈重发一次，Dashboard 上改的位置立刻生效

                telemetry.addLine("鸡你太美");
                telemetry.addData("Shooter Y (User 1)", shooterRequested);
                telemetry.addData("Shooter encoder ticks/s", "%.1f", shooter.getEncoderTicksPerSecond());
                telemetry.addData("Shooter", shooter.isReady() ? "READY" : "NOT READY");
                if (servo.isConnected()) {
                    telemetry.addData("Servo (A)", "%s  %.3f",
                            servo.isActive() ? "展开" : "收起", servo.getTargetPosition());
                }
                telemetry.addData("操作", "左摇杆移动，右摇杆转向，按住 Y 进球，按住 B 吐球，RB 投球，A 切换舵机");
                if (vision != null) {
                    telemetry.addData("Camera", vision.getCameraState());
                    telemetry.addData("Tags found", vision.getDetections().size());
                }
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            drive.stop();
            intake.stop();
            if (vision != null) {
                vision.close();
            }
        }
    }
}
