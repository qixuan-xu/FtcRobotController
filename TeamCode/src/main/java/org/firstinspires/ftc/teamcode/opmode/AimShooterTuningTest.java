package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.input.Controls;
import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.input.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.input.Toggle;
import org.firstinspires.ftc.teamcode.subsystem.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.BasketSelector;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystemForPrimeRobot;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.utils.TelemetryPadding;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

/**
 * 测试：瞄准 + 飞轮调参（合并了 AimingTest / ShooterSpeedTest / ServoTest 里和瞄准、飞轮相关的部分）。
 *
 * <p><b>瞄准用舵机，不动底盘。</b>瞄准舵机是<b>连续旋转舵机</b>：位置等于停止位置（0.5）时不转，
 * 高于它往一边转、低于它往另一边转，离得越远转得越快——位置是转速，不是角度。
 * 按住左扳机，PID 把偏差变成转速，舵机转着去对准 AprilTag；松开后舵机停下，可以用右摇杆手动转。
 * 摄像头必须装在随舵机一起转的机构上——舵机转了，摄像头看到的 bearing 才会跟着变小，
 * PID 才是闭环。要是装在不动的车身上，舵机会一直转。
 *
 * <p><b>瞄准的是篮子口，不是单张标签</b>（{@code Constants.AIM_AT_BASKET = true}）：今年每个篮子口是一组 4 张标签，
 * 组的原点就是篮子口中心。只选自己联盟的（{@code AIM_ALLIANCE}，运行中可以在第一项"阵营"里改），
 * 同时看到好几个就选更高的；屏幕上每个看到的标签组都会写"比摄像头高多少"和"为什么选 / 不选"。
 * 想让"太低的永远不选"，就把 {@code AIM_MIN_BASKET_HEIGHT_INCHES} 设在高、低两个数之间；
 * 摄像头不是水平的，就填 {@code AIM_CAMERA_PITCH_DEG}。
 *
 * <p><b>所有要调的数都是同一个套路：</b>用 A / X 选一项（屏幕上 [ ] 括起来的就是选中的），
 * 用十字键改它，转着的时候改马上生效。这里调的数<b>只在这个 OpMode 里有效</b>，不会改 Constants，
 * 调好后照屏幕底下"填回 Constants"那几行填进去。
 * <ul>
 *   <li>A / X：选下一项 / 上一项</li>
 *   <li>十字键 上/下：微调；右/左：粗调</li>
 *   <li>按下左摇杆：选中的这一项回到刚进来时的值</li>
 * </ul>
 * 可调的项：Tag ID、飞轮目标转速、飞轮转速闭环 P/I/D/F、瞄准 PID 的 P/I/D、舵机转速（速度、起转偏移、停止位置）。
 *
 * <p><b>操作 (gamepad1)：</b>
 * <ul>
 *   <li>按住 左扳机：舵机自动对准目标</li>
 *   <li>右摇杆 左/右：不按左扳机时手动转舵机</li>
 *   <li>LB：<b>舵机方向 正 ↔ 反</b>（运行时随时切）。症状：按住左扳机后舵机往远离目标的方向转 → 按一下 LB。
 *       切换后同一个位置值会往相反方向转；停止位置也会跟着镜像，切完舵机要是在慢慢爬，微调一下「停止位置」</li>
 *   <li>RB：飞轮 开 / 关（关的时候刹车），和主机器人 TeleOp 一样</li>
 *   <li>按住 Y 进球（送球去打），按住 B 吐球；没配置进料电机就跳过</li>
 *   <li>BACK：清飞轮统计（量打球掉速：先让飞轮到速，按 BACK，再按住 Y 送球，看「到速后最低」）</li>
 * </ul>
 *
 * <p><b>舵机和瞄准 PID 怎么调：</b>
 * ① 先调「停止位置」：不按左扳机、右摇杆也不推时，舵机应该纹丝不动；在 0.5 还慢慢爬就微调它。
 * ② 再调「起转偏移」：舵机中点附近有死区，位置离停止位置太近不会转。调到输出不为 0 时舵机刚好能转起来。
 * ③ PID 的输入是 bearing（度），输出变成舵机转速：位置 = 停止位置 ± max(|输出| × 速度, 起转偏移)。
 * P 和速度都是整体增益，先把速度定在 0.2 左右，然后只调 P / D：先只调 P，加到对准得又快又不抖，
 * 刚开始来回晃就退回一点；晃得压不住再加一点 D；停下来总差一点点再加一点点 I。
 *
 * <p><b>飞轮 PIDF 怎么调：</b>① 先把 P、I、D 都调到 0，只调 F，让实际转速稳在目标附近（略低一点没关系）；
 * ② 加 P 补上剩下的差、加快响应，加到刚开始震荡就退回一点；③ 还有稳态误差再加一点点 I；
 * ④ 过冲 / 震荡压不住再加一点 D。需要 {@code Constants.SHOOTER_USE_VELOCITY = true}（接了编码器）。
 *
 * <p><b>按 ▶ 之前（INIT 阶段）：量 ticks/圈。</b>飞轮电机不通电，可以用手自由转。在飞轮上做个记号，
 * 按 X 清零，用手把<b>飞轮</b>慢慢转整一圈回到记号，屏幕上的 ticks 就是
 * {@code Constants.SHOOTER_TICKS_PER_REV}。转 5 圈再除以 5 更准。
 *
 * <p>没接飞轮电机或舵机也能跑，只是对应的项没有。如果连着 FTC Dashboard，还会画
 * target_rpm / actual_rpm / aim_bearing / servo_pos 曲线，看过冲和震荡最直观。
 */
@TeleOp(name = "Test: Aim + Shooter Tuning", group = "Test")
public class AimShooterTuningTest extends LinearOpMode {
    private static final double MAX_RPM = 6000;      // goBILDA 裸电机空载最高约 6000 RPM
    private static final double AIM_TRIGGER = 0.3;   // 左扳机超过这个值算"按住"
    private static final double STICK_DEADZONE = 0.1;

    private static final Button NEXT_PARAM = Button.A;
    private static final Button PREV_PARAM = Button.X;
    private static final Button REVERSE_SERVO = Button.LEFT_BUMPER;
    private static final Button STATS_RESET = Button.BACK;

    private AimingSubsystem aiming;
    private boolean allianceBlue = "BLUE".equalsIgnoreCase(Constants.AIM_ALLIANCE);   // 瞄准篮子口时：蓝队 / 红队
    private ShooterSubsystem shooter;                // 没配置飞轮电机时为 null
    private IntakeSubsystemForPrimeRobot intake;     // 没配置进料电机时为 null

    private final List<Param> params = new ArrayList<>();
    private double targetRpm;
    private final double[] initialShooterPidf = new double[4];
    private final double[] shooterPidf = new double[4];
    private final double[] aimPid = new double[3];
    private boolean shooterDirty;                    // 转速 / PIDF 变了 → 统计重新记

    @Override
    public void runOpMode() {
        AprilTagLibrary gameTags = AprilTagGameDatabase.getCurrentGameTagLibrary();
        // 瞄准篮子口要用带标签组的库（30–45 会被当成 4 个标签组）；瞄准单张标签才把它们登记成单张。
        AprilTagLibrary library = Constants.AIM_AT_BASKET ? gameTags : AprilTagVision.individualTagLibrary(gameTags);
        try (AprilTagVision vision = new AprilTagVision(
                hardwareMap, AprilTagVision.DEFAULT_WEBCAM_NAME, library)) {
            aiming = new AimingSubsystem(hardwareMap, vision);
            applyTarget();
            aiming.setAutoPitchEnabled(false); // 同一个舵机拿来对准了，别让按距离自动俯仰抢着动
            shooter = tryCreateShooter();
            intake = tryCreateIntake();
            runTuning();
        }
    }

    private void runTuning() {
        GamepadEx pad = new GamepadEx(gamepad1);
        Toggle spinning = new Toggle(false);
        LoopDiagnostics loop = new LoopDiagnostics();
        TelemetryPadding padding = new TelemetryPadding();

        targetRpm = Constants.SHOOTER_TARGET_RPM;
        if (shooter != null) {
            // 刚进来时电机里的 PIDF（默认值或 Constants 里的自定义值）
            PIDFCoefficients hub = shooter.getVelocityPIDF();
            initialShooterPidf[0] = hub.p;
            initialShooterPidf[1] = hub.i;
            initialShooterPidf[2] = hub.d;
            initialShooterPidf[3] = hub.f;
            System.arraycopy(initialShooterPidf, 0, shooterPidf, 0, 4);
        }
        aimPid[0] = Constants.AIM_KP;
        aimPid[1] = Constants.AIM_KI;
        aimPid[2] = Constants.AIM_KD;
        aiming.setAimPid(aimPid[0], aimPid[1], aimPid[2]);
        aiming.setServoAimSpeed(Constants.AIM_SERVO_SPEED);
        buildParams();
        int selected = 0;

        // 统计：看到速快不快、过不过冲、打球掉多少
        ElapsedTime statsTimer = new ElapsedTime();
        double readySeconds = -1;       // 第一次进入容差带用了多久，-1 = 还没到
        double peakRpm = 0;             // 统计开始后的最高转速（减目标 = 过冲）
        double dipRpm = Double.NaN;     // 第一次到速之后的最低转速（打球掉速）
        boolean wasOn = false;
        boolean resetHeld = false;

        // Dashboard 画曲线（没连 Dashboard 也不影响）
        FtcDashboard dashboard = FtcDashboard.getInstance();
        Telemetry dash = dashboard != null ? dashboard.getTelemetry() : null;

        try {
            // INIT 阶段：松开飞轮电机，用手转飞轮量 ticks/圈；顺便看摄像头有没有看到标签
            aiming.stopServo();   // 连续旋转舵机：先发停止位置，别让它在 INIT 阶段自己转
            int zero = 0;
            if (shooter != null) {
                shooter.releaseForHandTurning();
                zero = shooter.getEncoderPosition();
            }
            while (opModeInInit()) {
                pad.readButtons();
                aiming.periodic(); // 只刷新视觉数据：舵机对准没打开、自动俯仰也关了，舵机不会动

                if (shooter != null) {
                    if (pad.wasJustPressed(Button.X)) {
                        zero = shooter.getEncoderPosition();
                    }
                    int ticks = shooter.getEncoderPosition() - zero;
                    telemetry.addLine("【量 ticks/圈】飞轮电机没通电，可以用手转");
                    telemetry.addLine("飞轮上做个记号 → 按 X 清零 → 用手把飞轮转整一圈回到记号");
                    telemetry.addData("ticks（从清零算起）", "%d", ticks);
                    telemetry.addData("按现在的 Constants 算", "%.2f 圈（SHOOTER_TICKS_PER_REV = %d）",
                            Math.abs(ticks) / (double) Constants.SHOOTER_TICKS_PER_REV,
                            Constants.SHOOTER_TICKS_PER_REV);
                    telemetry.addLine("转一圈显示 1.00 圈 = Constants 对了；不对就把上面的 ticks 填进去（转 5 圈再除以 5 更准）");
                    telemetry.addData("起始 PIDF", pidfText(initialShooterPidf)
                            + (Constants.SHOOTER_USE_CUSTOM_PIDF ? "（Constants 自定义）" : "（电机默认）"));
                    if (!Constants.SHOOTER_USE_VELOCITY) {
                        telemetry.addLine("⚠ SHOOTER_USE_VELOCITY = false：固定功率模式，调转速 / PIDF 不起作用");
                    }
                } else {
                    telemetry.addData("飞轮", "没找到 " + Constants.SHOOTER_NAME + "，只调瞄准");
                }
                if (intake == null) {
                    telemetry.addLine("没找到进料电机 intakeMotor1/2，不能送球");
                }
                telemetry.addLine();
                telemetry.addData("瞄准舵机", aiming.hasServo()
                        ? Constants.AIM_SERVO_NAME + " OK" : "⚠ 没找到 " + Constants.AIM_SERVO_NAME + "，只能看视觉数据");
                telemetry.addData("瞄准目标", Constants.AIM_AT_BASKET
                        ? "篮子口（" + (allianceBlue ? "蓝" : "红") + "队，AIM_ALLIANCE=" + Constants.AIM_ALLIANCE + "）"
                        : "单张标签 " + Constants.AIM_TARGET_TAG_ID);
                telemetry.addData("摄像头看到的标签", aiming.getDetections().size());
                telemetry.addLine("量完按 ▶ START。A/X 选项目，十字键调，按住左扳机自动对准，LB 切舵机方向，RB 开飞轮");
                telemetry.update();
            }
            if (isStopRequested()) {
                return;
            }

            while (opModeIsActive()) {
                loop.begin();
                pad.readButtons();

                // ---- 选项目、改数 ----
                if (pad.wasJustPressed(NEXT_PARAM)) {
                    selected = (selected + 1) % params.size();
                }
                if (pad.wasJustPressed(PREV_PARAM)) {
                    selected = (selected - 1 + params.size()) % params.size();
                }
                Param current = params.get(selected);
                double delta = 0;
                if (pad.wasJustPressed(Button.DPAD_UP))    delta += current.fine;
                if (pad.wasJustPressed(Button.DPAD_DOWN))  delta -= current.fine;
                if (pad.wasJustPressed(Button.DPAD_RIGHT)) delta += current.coarse;
                if (pad.wasJustPressed(Button.DPAD_LEFT))  delta -= current.coarse;
                if (delta != 0) {
                    current.adjust(delta);
                }
                boolean resetNow = gamepad1.left_stick_button;
                if (resetNow && !resetHeld) {
                    current.reset();
                }
                resetHeld = resetNow;

                // ---- 舵机方向：LB 随时切 ----
                if (pad.wasJustPressed(REVERSE_SERVO)) {
                    aiming.setServoReversed(!aiming.isServoReversed());
                }

                // ---- 瞄准：按住左扳机自动对准，否则右摇杆手动转 ----
                boolean aimHeld = gamepad1.left_trigger > AIM_TRIGGER;
                aiming.setServoAimActive(aimHeld);
                double stick = Math.abs(gamepad1.right_stick_x) > STICK_DEADZONE ? gamepad1.right_stick_x : 0.0;
                if (!aimHeld) {
                    // 代码里正 = 向左，摇杆往右是正 → 取反，摇杆往哪推转塔就往哪转。摇杆回中就是 0 → 舵机停
                    aiming.driveServo(-stick);
                }
                aiming.periodic();

                // ---- 飞轮：RB 开 / 关，关的时候刹车 ----
                boolean on = false;
                if (shooter != null) {
                    on = spinning.update(pad.wasJustPressed(Controls.START_SHOOTER));
                    if (on) {
                        shooter.startShooter(targetRpm);
                    } else {
                        shooter.brake();
                    }
                }

                // 开关 / 目标 / PIDF 一变，或者按了 BACK，统计重新记
                if (on != wasOn || shooterDirty || pad.wasJustPressed(STATS_RESET)) {
                    statsTimer.reset();
                    readySeconds = -1;
                    peakRpm = 0;
                    dipRpm = Double.NaN;
                    shooterDirty = false;
                }
                wasOn = on;

                // ---- 送球 ----
                if (intake != null) {
                    if (pad.isDown(Controls.INTAKE_IN)) {
                        intake.intake();
                    } else if (pad.isDown(Controls.INTAKE_OUT)) {
                        intake.outtake();
                    } else {
                        intake.stop();
                    }
                }

                double rpm = shooter != null ? shooter.getRpm() : 0;
                if (on) {
                    peakRpm = Math.max(peakRpm, rpm);
                    if (readySeconds < 0
                            && Math.abs(rpm - targetRpm) <= Constants.SHOOTER_READY_TOLERANCE_RPM) {
                        readySeconds = statsTimer.seconds();
                        dipRpm = rpm;
                    }
                    if (readySeconds >= 0) {
                        dipRpm = Math.min(dipRpm, rpm);
                    }
                }

                // ================= 屏幕 =================
                // 每一行都一直在、都很短（没数据就显示 --），翻到下面看的时候才不会跳
                // 瞄准
                boolean found = aiming.hasTarget();
                telemetry.addData("瞄准", aimHeld ? "舵机自动对准" : "右摇杆手动转");
                telemetry.addData("对准 (Aligned)", aiming.isAligned() ? "READY [已对准]" : "NOT ALIGNED");
                if (aiming.isClusterMode()) {
                    telemetry.addData("联盟", allianceBlue ? "蓝" : "红");
                    telemetry.addData("锁定篮子", found ? aiming.getActiveClusterName() : "--");
                } else {
                    telemetry.addData("设定 / 锁定 Tag", "%d / %s", aiming.getTargetTagId(),
                            aiming.getActiveMatchedTagId() != -1 ? String.valueOf(aiming.getActiveMatchedTagId()) : "--");
                }
                telemetry.addData("角度偏差", found ? String.format("%+.2f°（容差 ±%.1f）",
                        aiming.getAimErrorDegrees(), Constants.AIM_HEADING_TOLERANCE_DEG) : "--");
                telemetry.addData("偏角 / 出球口补偿", found ? String.format("%+.2f / %.2f",
                        aiming.getBearingDegrees(), aiming.getDesiredBearingDegrees()) : "--");
                telemetry.addData("直线距离", found ? String.format("%.2f in", aiming.getDistanceInches()) : "--");
                telemetry.addData("实测摄像头偏航", found ? String.format("%+.1f°（手动对准后填进 AIM_CAMERA_YAW_DEG，现在 %+.1f）",
                        aiming.getMeasuredCameraYawDegrees(), Constants.AIM_CAMERA_YAW_DEG) : "--");
                telemetry.addData("PID 输出", "%+.3f", aiming.getTurnPower());
                telemetry.addData("推荐转速", found
                        ? String.format("%.0f RPM", aiming.calculateRecommendedRpm(aiming.getDistanceInches())) : "--");
                telemetry.addData("丢失时", found ? "--" : lostSourceText());
                telemetry.addData("舵机指令", aiming.hasServo()
                        ? String.format("%.3f（%s）", aiming.getServoPosition(), motionText())
                        : "⚠ 没找到 " + Constants.AIM_SERVO_NAME);
                telemetry.addData("舵机方向", aiming.isServoReversed() ? "REVERSE 反" : "FORWARD 正");
                telemetry.addLine();

                // 飞轮
                if (shooter != null) {
                    telemetry.addData("飞轮", on ? "ON 转" : "OFF 刹车");
                    telemetry.addData("目标 / 实际转速", "%.0f / %.0f RPM", targetRpm, rpm);
                    telemetry.addData("差值", "%+.0f RPM", rpm - targetRpm);
                    telemetry.addData("状态", !on ? "--" : shooter.isReady() ? "READY 可以送球" : "还没到速");
                    telemetry.addData("到速用时", on && readySeconds >= 0 ? String.format("%.2f s", readySeconds) : "--");
                    telemetry.addData("最高 / 过冲", on
                            ? String.format("%.0f / %+.0f", peakRpm, peakRpm - targetRpm) : "--");
                    telemetry.addData("打球掉速最低", on && !Double.isNaN(dipRpm)
                            ? String.format("%.0f（%+.0f）", dipRpm, dipRpm - targetRpm) : "--");
                    telemetry.addData("整机发射就绪", aiming.isReadyToShoot(shooter) ? "★ READY ★" : "WAITING");
                    telemetry.addData("电池", "%.2f V", batteryVoltage());
                    if (!Constants.SHOOTER_USE_VELOCITY) {
                        telemetry.addLine("⚠ 固定功率模式，调转速 / PIDF 不起作用");
                    }
                }
                telemetry.addLine();

                // 可调的项
                telemetry.addData("▼ 选中", current.group + " " + current.label);
                for (String group : groupNames()) {
                    telemetry.addData(group, groupText(group, current));
                }
                telemetry.addLine("A/X 选项  十字键 上/下 微调 右/左 粗调  按下左摇杆 恢复选中项");
                telemetry.addLine("左扳机 自动对准  右摇杆 手动转舵机  LB 舵机方向正/反  RB 开/关飞轮"
                        + (intake != null ? "  Y 送球 B 吐球" : "") + "  BACK 清统计");
                telemetry.addLine();
                telemetry.addData("调好后填回 Constants (瞄准)",
                        "AIM_KP=%.4f  AIM_KI=%.4f  AIM_KD=%.4f  AIM_SERVO_SPEED=%.3f  AIM_SERVO_MIN_OFFSET=%.3f"
                                + "  AIM_SERVO_STOP_POS=%.3f  AIM_SERVO_REVERSED=%b",
                        aimPid[0], aimPid[1], aimPid[2], aiming.getServoAimSpeed(), aiming.getServoMinOffset(),
                        aiming.getServoStopPos(), aiming.isServoReversed());
                if (shooter != null) {
                    telemetry.addData("调好后填回 Constants (飞轮)",
                            "SHOOTER_TARGET_RPM=%.0f  SHOOTER_PIDF_P/I/D/F=%.2f / %.2f / %.2f / %.2f（SHOOTER_USE_CUSTOM_PIDF 要是 true）",
                            targetRpm, shooterPidf[0], shooterPidf[1], shooterPidf[2], shooterPidf[3]);
                }
                loop.addTo(telemetry);
                // 标签列表行数忽多忽少：放最下面并补齐
                padding.pad(telemetry, addTagPositions(aiming.getDetections()));
                telemetry.update();

                if (dash != null) {
                    dash.addData("target_rpm", on ? targetRpm : 0);
                    dash.addData("actual_rpm", rpm);
                    dash.addData("aim_bearing", aiming.hasTarget() ? aiming.getBearingDegrees() : 0);
                    dash.addData("aim_error", aiming.getAimErrorDegrees());   // PID 要压到 0 的就是这个
                    dash.addData("servo_pos", aiming.getServoPosition());
                    dash.update();
                }
            }
        } finally {
            aiming.setServoAimActive(false);
            aiming.stopServo();   // 连续旋转舵机：结束前一定要发停止位置，不然它会一直转
            if (shooter != null) {
                shooter.stop();
            }
            if (intake != null) {
                intake.stop();
            }
        }
    }

    // ==================== 可调项 ====================

    private void buildParams() {
        params.clear();
        if (Constants.AIM_AT_BASKET) {
            double initialAlliance = "BLUE".equalsIgnoreCase(Constants.AIM_ALLIANCE) ? 1 : 0;
            params.add(new Param("目标篮子", "阵营(0红 1蓝)", 1, 1, 0, 1, 0,
                    () -> allianceBlue ? 1 : 0,
                    v -> {
                        allianceBlue = v >= 0.5;
                        applyTarget();
                    },
                    initialAlliance));
        } else {
            params.add(new Param("目标 Tag", "ID", 1, 5, 0, 999, 0,
                    aiming::getTargetTagId,
                    v -> aiming.setTargetTagId((int) Math.round(v)),
                    Constants.AIM_TARGET_TAG_ID));
        }
        if (shooter != null) {
            params.add(new Param("飞轮转速", "RPM", 10, 100, 0, MAX_RPM, 0,
                    () -> targetRpm,
                    v -> {
                        targetRpm = v;
                        shooterDirty = true;
                    },
                    Constants.SHOOTER_TARGET_RPM));
            String[] names = {"P", "I", "D", "F"};
            double[] fine = {0.5, 0.1, 0.1, 0.1};     // P 的数通常比较大，步长也大一点
            double[] coarse = {5, 1, 1, 1};
            for (int i = 0; i < 4; i++) {
                final int index = i;
                params.add(new Param("飞轮 PIDF", names[i], fine[i], coarse[i], 0, 1000, 2,
                        () -> shooterPidf[index],
                        v -> setShooterPidf(index, v),
                        initialShooterPidf[i]));
            }
        }
        String[] aimNames = {"P", "I", "D"};
        double[] aimFine = {0.005, 0.001, 0.0005};
        double[] aimCoarse = {0.02, 0.01, 0.005};
        int[] aimDecimals = {3, 3, 4};
        double[] aimInitial = {Constants.AIM_KP, Constants.AIM_KI, Constants.AIM_KD};
        for (int i = 0; i < 3; i++) {
            final int index = i;
            params.add(new Param("瞄准 PID", aimNames[i], aimFine[i], aimCoarse[i], 0, 1, aimDecimals[i],
                    () -> aimPid[index],
                    v -> setAimPid(index, v),
                    aimInitial[i]));
        }
        // 连续旋转舵机：位置 = 停止位置 ± max(|PID 输出| × 速度, 起转偏移)
        params.add(new Param("舵机转速", "速度", 0.01, 0.05, 0, 0.5, 3,
                aiming::getServoAimSpeed,
                aiming::setServoAimSpeed,
                Constants.AIM_SERVO_SPEED));
        params.add(new Param("舵机转速", "起转", 0.005, 0.02, 0, 0.5, 3,
                aiming::getServoMinOffset,
                aiming::setServoMinOffset,
                Constants.AIM_SERVO_MIN_OFFSET));
        params.add(new Param("舵机转速", "停止位置", 0.005, 0.02, 0, 1, 3,
                aiming::getServoStopPos,
                aiming::setServoStopPos,
                Constants.AIM_SERVO_STOP_POS));
    }

    /** 瞄准篮子口就按阵营选自己的两个标签组，否则瞄准单张标签。 */
    private void applyTarget() {
        if (Constants.AIM_AT_BASKET) {
            aiming.setTargetClusters(BasketSelector.clusterNames(allianceBlue ? "BLUE" : "RED"));
        } else {
            aiming.setTargetTagId(Constants.AIM_TARGET_TAG_ID);
        }
    }

    /** 没看到标签时它在干什么：预瞄 / 往最后消失的那一侧继续转 / 不动。 */
    private String lostSourceText() {
        switch (aiming.getAimSource()) {
            case PRE_AIM:
                return String.format("预瞄 %+.1f°", aiming.getPreAimBearingDegrees());
            case LOST_HOLD:
                return "往最后一侧找";
            default:
                return "不动";
        }
    }

    /** 舵机现在在干什么：停，还是往哪边转。 */
    private String motionText() {
        double pos = aiming.getServoPosition();
        double stop = aiming.getServoStopPos();
        if (Math.abs(pos - stop) < 1e-6) {
            return "停";
        }
        return pos > stop ? "往大转" : "往小转";
    }

    private void setShooterPidf(int index, double value) {
        shooterPidf[index] = value;
        // 只在真的改了才写硬件；固定功率模式写了也没用，跳过
        if (Constants.SHOOTER_USE_VELOCITY) {
            shooter.setVelocityPIDF(shooterPidf[0], shooterPidf[1], shooterPidf[2], shooterPidf[3]);
        }
        shooterDirty = true;
    }

    private void setAimPid(int index, double value) {
        aimPid[index] = value;
        aiming.setAimPid(aimPid[0], aimPid[1], aimPid[2]);
    }

    /** 屏幕上按什么顺序列出分组（保持 params 里第一次出现的顺序）。 */
    private List<String> groupNames() {
        List<String> groups = new ArrayList<>();
        for (Param p : params) {
            if (!groups.contains(p.group)) {
                groups.add(p.group);
            }
        }
        return groups;
    }

    /** "P=10.00  [I=3.00]  D=0.00"，选中的那一项用 [ ] 括起来。 */
    private String groupText(String group, Param selected) {
        StringBuilder sb = new StringBuilder();
        for (Param p : params) {
            if (!p.group.equals(group)) {
                continue;
            }
            String term = p.label + "=" + p.text();
            if (sb.length() > 0) {
                sb.append("  ");
            }
            sb.append(p == selected ? "[" + term + "]" : term);
        }
        return sb.toString();
    }

    private static String pidfText(double[] pidf) {
        return String.format("P=%.2f  I=%.2f  D=%.2f  F=%.2f", pidf[0], pidf[1], pidf[2], pidf[3]);
    }

    /** 一个能用十字键调的数：读、写、微调步长、粗调步长、范围、显示小数位、初始值。 */
    private static final class Param {
        final String group;
        final String label;
        final double fine;
        final double coarse;
        final double min;
        final double max;
        final int decimals;
        final DoubleSupplier getter;
        final DoubleConsumer setter;
        final double initial;

        Param(String group, String label, double fine, double coarse, double min, double max,
              int decimals, DoubleSupplier getter, DoubleConsumer setter, double initial) {
            this.group = group;
            this.label = label;
            this.fine = fine;
            this.coarse = coarse;
            this.min = min;
            this.max = max;
            this.decimals = decimals;
            this.getter = getter;
            this.setter = setter;
            this.initial = initial;
        }

        void adjust(double delta) {
            // 四舍五入到显示的小数位，免得 0.1 加多了出现 3.0000000000000004
            double scale = Math.pow(10, decimals);
            double value = MathUtils.clamp(getter.getAsDouble() + delta, min, max);
            setter.accept(Math.round(value * scale) / scale);
        }

        void reset() {
            setter.accept(initial);
        }

        String text() {
            return String.format("%." + decimals + "f", getter.getAsDouble());
        }
    }

    // ==================== 硬件 / 视觉 ====================

    /** 飞轮电机没配置也能只调瞄准。 */
    private ShooterSubsystem tryCreateShooter() {
        try {
            return new ShooterSubsystem(hardwareMap);
        } catch (IllegalArgumentException e) {
            return null;
        }
    }

    /** 进料电机没配置也能只测飞轮和瞄准。 */
    private IntakeSubsystemForPrimeRobot tryCreateIntake() {
        try {
            return new IntakeSubsystemForPrimeRobot(hardwareMap);
        } catch (IllegalArgumentException e) {
            return null;
        }
    }

    /** 取所有电压传感器里最低的那个（0 表示没读到）。 */
    private double batteryVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) {
                min = Math.min(min, v);
            }
        }
        return Double.isInfinite(min) ? 0 : min;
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
                    telemetry.addData(label, "%.0f, %.0f px (no 3D)", tag.center.x, tag.center.y);
                } else {
                    telemetry.addData(label, "X %+.1f  Y %+.1f  Z %+.1f in", pose.x, pose.y, pose.z);
                }
                lines++;
            } else if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = cluster.metadata.name;
                if (pose == null) {
                    telemetry.addData(name, "(no 3D pose)");
                    lines++;
                } else {
                    double height = BasketSelector.heightAboveCamera(pose.y, pose.z, Constants.AIM_CAMERA_PITCH_DEG);
                    telemetry.addData(name, "高 %+.1f  距 %.1f  偏 %+.1f°", height, pose.range, pose.bearing);
                    telemetry.addData("  └", "%d%%  %s", cluster.percentClusterFound, clusterNote(name, height));
                    lines += 2;
                }
            }
        }
        return lines;
    }

    /** 这个标签组为什么选 / 不选，直接显示在屏幕上，调"最低高度"时对着看。 */
    private String clusterNote(String name, double heightInches) {
        if (name.equalsIgnoreCase(aiming.getActiveClusterName())) {
            return "← 瞄准这个";
        }
        boolean mine = false;
        for (String own : BasketSelector.clusterNames(allianceBlue ? "BLUE" : "RED")) {
            mine |= own.equalsIgnoreCase(name);
        }
        if (!mine) {
            return "不选：别的联盟";
        }
        if (heightInches < Constants.AIM_MIN_BASKET_HEIGHT_INCHES) {
            return "不选：太低";
        }
        return "不选：有更高的";
    }
}
