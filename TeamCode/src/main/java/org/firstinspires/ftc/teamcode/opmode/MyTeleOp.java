package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.input.Controls;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystemForPrimeRobot;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;

@TeleOp(name = "My TeleOp For Primary Robot", group = "Template")
public class MyTeleOp extends LinearOpMode {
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
            telemetry.update();
            Controls controls = new Controls(gamepad1, gamepad2);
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

                //note 回头做： Y投球

                boolean shooterRequested = controls.shooter();
                if (shooterRequested) {
                    shooter.startShooter();
                }else{
                    shooter.stop();
                }

                telemetry.addLine("鸡你太美");
                telemetry.addData("Shooter Y (User 1)", shooterRequested);
                telemetry.addData("Shooter encoder ticks/s", "%.1f", shooter.getEncoderTicksPerSecond());
                telemetry.addData("Shooter", shooter.isReady() ? "READY" : "NOT READY");
                telemetry.addData("操作", "左摇杆移动，右摇杆转向，按住 A 进球，按住 B 吐球");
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
