package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystem.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.TelemetryPadding;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * AimingSubsystem 瞄准子系统测试与调试 OpMode。
 *
 * <p>操作说明：
 * <ul>
 *   <li><b>按住 Gamepad1 A 键（或 左 Trigger）</b>：启动自动旋转对准目标。</li>
 *   <li><b>按 Gamepad1 D-Pad 上/下</b>：手动调整发射俯仰舵机角度。</li>
 *   <li><b>按 Gamepad1 X / Y</b>：切换瞄准的 AprilTag ID。</li>
 *   <li><b>按 Gamepad1 D-Pad 左</b>：恢复默认目标 ID。</li>
 *   <li><b>按 Gamepad1 B 键</b>：开启/关闭飞轮电机进行对准发射测试。</li>
 * </ul>
 *
 * <p><b>已合并</b>进 {@link AimShooterTuningTest}（"Test: Aim + Shooter Tuning"），那边瞄准改用舵机、
 * 不再动底盘。这个旧的底盘瞄准版本先用 {@code @Disabled} 从 Driver Station 列表里藏起来，确认不要了可以直接删。
 */
@Disabled
@TeleOp(name = "Test: Aiming Subsystem", group = "Test")
public class AimingTest extends LinearOpMode {
    private static final int DEFAULT_TARGET_TAG_ID = 33;
    private static final double MAX_TEST_TURN_POWER = 0.30;

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        AprilTagLibrary gameTags = AprilTagGameDatabase.getCurrentGameTagLibrary();
        try (AprilTagVision vision = new AprilTagVision(
                hardwareMap, AprilTagVision.DEFAULT_WEBCAM_NAME, individualTagLibrary(gameTags))) {
            AimingSubsystem aiming = new AimingSubsystem(hardwareMap, vision);
            aiming.setTargetTagId(DEFAULT_TARGET_TAG_ID);
            runTest(drive, aiming);
        }
    }

    private void runTest(DriveSubsystem drive, AimingSubsystem aiming) {
        // 可选初始化发射器
        ShooterSubsystem shooter;
        try {
            shooter = new ShooterSubsystem(hardwareMap);
        } catch (Exception e) {
            shooter = null;
            telemetry.addData("Shooter", "未找到 Shooter 硬件，仅测试瞄准与姿态控制");
        }

        telemetry.addData("Status", "Initialized. Press Play to start.");
        telemetry.update();

        waitForStart();

        boolean dpadUpPressed = false;
        boolean dpadDownPressed = false;
        boolean xPressed = false;
        boolean yPressed = false;

        TelemetryPadding padding = new TelemetryPadding();
        while (opModeIsActive()) {
            // 运行子系统的 periodic 逻辑
            aiming.periodic();

            // 手柄控制按键检测
            boolean autoAimRequested = gamepad1.a || (gamepad1.left_trigger > 0.3);

            // 摇杆手动移动
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double manualTurn = -gamepad1.right_stick_x;

            double[] wheelPowers;
            double automaticTurn = 0.0;
            if (autoAimRequested && aiming.hasTarget()) {
                automaticTurn = MathUtils.clamp(
                        aiming.getTurnPower(), -MAX_TEST_TURN_POWER, MAX_TEST_TURN_POWER);
                wheelPowers = drive.getController().updateWithTurnPower(forward, strafe, automaticTurn);
            } else {
                wheelPowers = drive.drive(forward, strafe, manualTurn);
            }

            // D-Pad 上下手动调整俯仰角度（每次增减 0.02）
            if (gamepad1.dpad_up && !dpadUpPressed) {
                aiming.setPitchPosition(aiming.getPitchPosition() + 0.02);
            }
            dpadUpPressed = gamepad1.dpad_up;

            if (gamepad1.dpad_down && !dpadDownPressed) {
                aiming.setPitchPosition(aiming.getPitchPosition() - 0.02);
            }
            dpadDownPressed = gamepad1.dpad_down;

            // X / Y 键加减切换单目标 Tag ID
            if (gamepad1.x && !xPressed) {
                int current = aiming.getTargetTagId();
                aiming.setTargetTagId(current <= 1 ? 1 : current - 1);
            }
            xPressed = gamepad1.x;

            if (gamepad1.y && !yPressed) {
                int current = aiming.getTargetTagId();
                aiming.setTargetTagId(current < 0 ? 1 : current + 1);
            }
            yPressed = gamepad1.y;

            // D-Pad 左恢复默认目标。
            if (gamepad1.dpad_left) {
                aiming.setTargetTagId(DEFAULT_TARGET_TAG_ID);
            }

            // B 键控制 Shooter 测试
            if (shooter != null) {
                if (gamepad1.b) {
                    shooter.startShooter();
                } else {
                    shooter.stop();
                }
            }

            // Remote Telemetry 调试输出
            telemetry.addData("Auto Aim Held", autoAimRequested);
            telemetry.addData("Auto Turn", "%.3f", automaticTurn);
            telemetry.addData("Wheel Command", "FL %+.2f  FR %+.2f  RL %+.2f  RR %+.2f",
                    wheelPowers[0], wheelPowers[1], wheelPowers[2], wheelPowers[3]);
            telemetry.addData("设定目标 ID (Set Target)", aiming.getTargetTagId());
            telemetry.addData("实际锁定 Tag ID (Active Lock)", aiming.getActiveMatchedTagId() != -1 ? aiming.getActiveMatchedTagId() : "NONE");
            telemetry.addData("目标捕获 (Has Target)", aiming.hasTarget() ? "YES [已锁定]" : "NO [未找到]");

            boolean found = aiming.hasTarget();
            telemetry.addData("直线距离 (Distance)", found
                    ? String.format("%.2f in", aiming.getDistanceInches()) : "--");
            telemetry.addData("角度偏差 (Bearing)", found
                    ? String.format("%.2f deg", aiming.getBearingDegrees()) : "--");
            telemetry.addData("推荐发射转速 (Rec. RPM)", found
                    ? String.format("%.0f RPM", aiming.calculateRecommendedRpm(aiming.getDistanceInches())) : "--");
            telemetry.addData("推荐俯仰角度 (Rec. Pitch)", found
                    ? String.format("%.3f", aiming.calculateRecommendedPitch(aiming.getDistanceInches())) : "--");

            telemetry.addData("底盘是否对准 (Aligned)", aiming.isAligned() ? "READY [已对准]" : "NOT ALIGNED");
            telemetry.addData("俯仰舵机位置 (Pitch Servo)", "%.3f", aiming.getPitchPosition());

            if (shooter != null) {
                telemetry.addData("飞轮就绪 (Shooter Ready)", shooter.isReady());
                telemetry.addData("整机发射就绪 (Ready To Shoot)", aiming.isReadyToShoot(shooter) ? "★★★ READY TO SHOOT ★★★" : "WAITING");
            }

            padding.pad(telemetry, addTagPositions(aiming.getDetections()));
            telemetry.update();
            sleep(20);
        }
    }

    private static AprilTagLibrary individualTagLibrary(AprilTagLibrary gameTags) {
        // SDK 12 的 BIOBUZZ 组成员是 30–45，每张标签边长 3.25 英寸。
        AprilTagLibrary.Builder library = new AprilTagLibrary.Builder().addTags(gameTags);
        for (int id = 30; id <= 45; id++) {
            library.addTag(id, "Tag " + id, 3.25, DistanceUnit.INCH);
        }

        // SDK 示例标签组的两张标签边长都是 3 英寸。
        return library.addTag(581, "Tag 581", 3.0, DistanceUnit.INCH)
                .addTag(582, "Tag 582", 3.0, DistanceUnit.INCH)
                .build();
    }

    /** @return 写了几行 */
    private int addTagPositions(List<AprilTagDetection> detections) {
        telemetry.addData("AprilTags (camera)", detections.size());
        int lines = 1;
        for (AprilTagDetection detection : detections) {
            AprilTagPoseFtc pose = detection.ftcPose;
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                String label = "Tag #" + tag.id;
                if (pose == null) {
                    telemetry.addData(label, "Center %.0f, %.0f px (no 3D pose)",
                            tag.center.x, tag.center.y);
                } else {
                    telemetry.addData(label, "X %+.1f  Y %+.1f  Z %+.1f in", pose.x, pose.y, pose.z);
                }
                lines++;
            }
        }
        return lines;
    }
}
