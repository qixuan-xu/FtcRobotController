package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.input.Controls;
import org.firstinspires.ftc.teamcode.input.Toggle;
import org.firstinspires.ftc.teamcode.subsystem.AimFallbackPolicy;
import org.firstinspires.ftc.teamcode.subsystem.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.BasketSelector;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystemForPrimeRobot;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;

/**
 * 主机器人 TeleOp：开车、进料、飞轮，加上自动瞄准。
 *
 * <p><b>瞄准（gamepad1）：</b>按住左扳机，舵机带着摄像头自动对准自己联盟的篮子口；松开就停。
 * 不按左扳机时，十字键 左 / 右 手动把舵机往左 / 往右转（先转到篮子附近，自动对准才找得到）。
 * 按 ▶ 之前（INIT）十字键 左 = 红队，右 = 蓝队，默认听 {@code Constants.AIM_ALLIANCE}。
 * 没接摄像头就没有瞄准；没接瞄准舵机只看数据，舵机不动。调参请用 "Test: Aim + Shooter Tuning"。
 *
 * <p><b>发射转速（gamepad1）：</b>十字键 上 / 下 每按一下加 / 减 {@code Controls.RPM_STEP}，飞轮转着的时候改也马上生效。
 * 只在这次运行里有效，停掉 OpMode 后回到 {@code Constants.SHOOTER_TARGET_RPM}。
 *
 * <p>程序不会自己发射：屏幕上显示 READY TO SHOOT 之后，还是由司机按 Y / X 送球。
 */
@TeleOp(name = "My TeleOp For Primary Robot", group = "Template")
public class MyTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        // ① 初始化：建对象、抓硬件
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        IntakeSubsystemForPrimeRobot intake = new IntakeSubsystemForPrimeRobot(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        String webcamName = AprilTagVision.DEFAULT_WEBCAM_NAME;
        // 瞄准篮子口要用带标签组的库；瞄准单张标签才把 30–45 登记成单张标签
        AprilTagLibrary gameTags = AprilTagGameDatabase.getCurrentGameTagLibrary();
        AprilTagLibrary tagLibrary = Constants.AIM_AT_BASKET ? gameTags : AprilTagVision.individualTagLibrary(gameTags);
        AprilTagVision vision = hardwareMap.tryGet(WebcamName.class, webcamName) == null
                ? null : new AprilTagVision(hardwareMap, webcamName, tagLibrary);
        // 瞄准：有摄像头才有。瞄准舵机没配置也能建，只是不转。
        AimingSubsystem aiming = vision == null ? null : new AimingSubsystem(hardwareMap, vision);
        boolean allianceBlue = "BLUE".equalsIgnoreCase(Constants.AIM_ALLIANCE);
        LoopDiagnostics loop = new LoopDiagnostics();
        try {
            if (aiming != null) {
                aiming.setAutoPitchEnabled(false); // 连续旋转舵机：位置是转速，别让自动俯仰把它当角度发
                aiming.stopServo();                // 先发停止位置，免得开机就转
                applyAimTarget(aiming, allianceBlue);
            }
            Controls controls = new Controls(gamepad1, gamepad2);
            Toggle shooterOn = new Toggle(false); // RB 按一下切换：转 / 不转
            Toggle intake1On = new Toggle(false); // Y 按一下切换 intakeMotor1

            // ② INIT：等你按 ▶，期间可以选阵营、看摄像头有没有看到篮子
            while (opModeInInit()) {
                controls.update();
                boolean allianceChanged = false;
                if (controls.allianceRed()) {
                    allianceBlue = false;
                    allianceChanged = true;
                }
                if (controls.allianceBlue()) {
                    allianceBlue = true;
                    allianceChanged = true;
                }
                if (aiming != null) {
                    if (allianceChanged) {
                        applyAimTarget(aiming, allianceBlue);
                    }
                    aiming.periodic(); // 只刷新视觉：对准没打开、自动俯仰也关了，舵机不会动
                }

                telemetry.addLine("准备好了，按 ▶ START");
                telemetry.addData("发射转速（十字键 上 / 下）", "%.0f RPM", controls.shooterRpm());
                if (vision == null) {
                    telemetry.addData("Camera", "未配置 %s，AprilTag 和自动瞄准已停用", webcamName);
                } else {
                    telemetry.addData("阵营（十字键 左 = 红，右 = 蓝）", allianceBlue ? "蓝队" : "红队");
                    telemetry.addData("Camera", vision.getCameraState());
                    telemetry.addData("瞄准舵机", aiming.hasServo()
                            ? Constants.AIM_SERVO_NAME + " OK" : "⚠ 没找到 " + Constants.AIM_SERVO_NAME + "，只能看数据");
                    boolean found = aiming.hasTarget();
                    telemetry.addData("看到篮子", found ? "有" : "没有");
                    if (aiming.isClusterMode()) {
                        telemetry.addData("篮子", found ? aiming.getActiveClusterName() : "--");
                        telemetry.addData("比摄像头高", found
                                ? String.format("%+.1f in", aiming.getActiveClusterHeightInches()) : "--");
                    }
                }
                // 按键说明只在 INIT 显示，比赛时屏幕短一点
                telemetry.addLine();
                telemetry.addLine("左摇杆移动，右摇杆转向");
                telemetry.addLine("Y 开关进料 1，按住 X 转进料 2");
                telemetry.addLine("按住 B 吐球，RB 开/关发射");
                telemetry.addLine("十字键 上/下 调转速");
                telemetry.addLine("按住左扳机自动瞄准");
                telemetry.addLine("十字键 左/右 手动转瞄准舵机");
                telemetry.update();
            }
            if (isStopRequested()) {
                return;
            }

            // ③ 主循环：一直跑到你按停止
            while (opModeIsActive()) {
                controls.update();
                //NOTE 移动
                loop.begin();
                drive.drive(controls.forward(), controls.strafe(), controls.turn());


                //NOTE Y 开关进料电机 1；按住 X 转进料电机 2；按住 B 两个一起吐球
                boolean intake1Requested = intake1On.update(controls.intake1Toggle());
                boolean intake2Requested = controls.intake2Run();
                if (controls.intakeOut()) {
                    intake.outtake();
                } else {
                    intake.intake(intake1Requested, intake2Requested);
                }

                //NOTE RB 按一下开始转，再按一下停（停的时候刹车）
                boolean shooterRequested = shooterOn.update(controls.shooterToggle());
                if (shooterRequested) {
                    shooter.startShooter(controls.shooterRpm());
                } else {
                    shooter.brake();
                }

                //NOTE 按住左扳机：舵机自动对准；不按：十字键左 / 右手动转，都不按就停
                boolean aimHeld = false;
                int manualTurn = 0;
                if (aiming != null) {
                    aimHeld = controls.aimHeld();
                    manualTurn = controls.aimManualTurn();
                    aiming.setServoAimActive(aimHeld);
                    if (!aimHeld) {
                        aiming.driveServo(manualTurn * Constants.AIM_MANUAL_POWER);
                    }
                    aiming.periodic();
                }

                // 屏幕：每一行都一直在、都很短（没数据就显示 --），翻到下面看的时候才不会跳
                telemetry.addLine("鸡你太美");
                telemetry.addData("目标 RPM (十字键 上/下)", "%.0f", controls.shooterRpm());
                telemetry.addData("Shooter RPM", "%.0f", shooter.getRpm());
                telemetry.addData("Shooter (RB 切换)", shooterRequested ? "ON 转" : "OFF 刹车");
                telemetry.addData("Shooter", shooter.isReady() ? "READY" : "NOT READY");
                if (aiming != null) {
                    addAimTelemetry(aiming, shooter, allianceBlue, aimHeld, manualTurn);
                }
                telemetry.addData("intakeMotor1 (Y 切换)", intake1Requested ? "ON" : "OFF");
                telemetry.addData("intakeMotor2 (按住 X)", intake2Requested ? "ON" : "OFF");
                telemetry.addData("intakeMotor2 RPM", "%.0f", intake.getMotor2Rpm());
                if (vision != null) {
                    telemetry.addData("Camera", vision.getCameraState());
                    telemetry.addData("Tags found", vision.getDetections().size());
                }
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            if (aiming != null) {
                aiming.setServoAimActive(false);
                aiming.stopServo(); // 连续旋转舵机：结束前一定要发停止位置，不然它会一直转
            }
            shooter.stop();
            drive.stop();
            intake.stop();
            if (vision != null) {
                vision.close();
            }
        }
    }

    /** 瞄准篮子口就按阵营选自己的两个标签组，否则瞄准单张标签。 */
    private static void applyAimTarget(AimingSubsystem aiming, boolean allianceBlue) {
        if (Constants.AIM_AT_BASKET) {
            aiming.setTargetClusters(BasketSelector.clusterNames(allianceBlue ? "BLUE" : "RED"));
        } else {
            aiming.setTargetTagId(Constants.AIM_TARGET_TAG_ID);
        }
    }

    /** 行数固定：看不到目标时显示 --，不增减行。 */
    private void addAimTelemetry(AimingSubsystem aiming, ShooterSubsystem shooter, boolean allianceBlue,
                                 boolean aimHeld, int manualTurn) {
        boolean found = aiming.hasTarget();
        telemetry.addData("整机发射就绪", aiming.isReadyToShoot(shooter) ? "★ READY ★" : "WAITING");
        telemetry.addData("对准", aiming.isAligned() ? "READY [已对准]" : "NOT ALIGNED");
        telemetry.addData("瞄准", aimHeld ? "自动对准中" : manualTurn != 0 ? "手动转" : "松开");
        if (!aiming.hasServo()) { // 配置问题，整场都不变
            telemetry.addData("⚠ 瞄准舵机", "没找到 " + Constants.AIM_SERVO_NAME);
        }
        if (aiming.isClusterMode()) {
            telemetry.addData("联盟", allianceBlue ? "蓝" : "红");
            telemetry.addData("锁定篮子", found ? aiming.getActiveClusterName() : "--");
        } else {
            telemetry.addData("目标 / 锁定 Tag", "%d / %s", aiming.getTargetTagId(),
                    aiming.getActiveMatchedTagId() != -1 ? String.valueOf(aiming.getActiveMatchedTagId()) : "--");
        }
        telemetry.addData("偏差", found ? String.format("%+.2f°（容差 ±%.1f）",
                aiming.getAimErrorDegrees(), Constants.AIM_HEADING_TOLERANCE_DEG) : "--");
        telemetry.addData("距离", found ? String.format("%.1f in", aiming.getDistanceInches()) : "--");
        telemetry.addData("延迟补偿", found ? String.format("%+.2f°（%.0f ms）",
                aiming.getLatencyCorrectionDegrees(), Constants.CAMERA_LATENCY_MS) : "--");
        if (aiming.isClusterMode()) {
            telemetry.addData("比摄像头高", found
                    ? String.format("%+.1f in", aiming.getActiveClusterHeightInches()) : "--");
        }
        telemetry.addData("丢失后找回",
                aiming.getAimSource() == AimFallbackPolicy.Source.LOST_HOLD ? "正在转" : "--");
    }
}
