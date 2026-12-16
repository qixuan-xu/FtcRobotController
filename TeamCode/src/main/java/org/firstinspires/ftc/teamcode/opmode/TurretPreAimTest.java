package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.input.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.sensor.Odometry;
import org.firstinspires.ftc.teamcode.sensor.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystem.AimingSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TurretTracker;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.GoalBearing;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.TurretSpeedFile;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;

import java.util.function.BooleanSupplier;

/**
 * 测试：转塔归零 + 里程计预瞄（和 "Test: Aim + Shooter Tuning" 分开，那个程序不动）。
 *
 * <p>做三件事：
 * <ol>
 *   <li><b>归零</b>：微动开关在行程正中间（0°，正对车头）。按 ▶ 后转塔先往 {@code TURRET_HOME_DIRECTION} 那边找开关，
 *       找不到就掉头。碰到开关先停稳，冲过头了就慢慢往回转（{@code TURRET_HOMING_SLOW_POWER}），停下来时压着开关才算完成，
 *       角度从此已知（{@code TURRET_HOME_ANGLE_DEG}）。
 *       之后转塔每次扫过开关，估算角度都会被拉回准确值。</li>
 *   <li><b>预瞄</b>：已归零 + 有里程计 + 知道球门位置时，摄像头看不到标签，转塔也会按里程计算出的方位角转向球门；
 *       摄像头一看到标签就交还给视觉。同时"丢失后继续转"也一直在起作用。</li>
 *   <li><b>限位</b>：估算角度到了右端（开关往右 {@code TURRET_RIGHT_RANGE_DEG}）或左端（往左 {@code TURRET_LEFT_RANGE_DEG}）
 *       还往外转，转塔输出压成 0。开关在中间，压着它不挡方向。</li>
 *   <li><b>绕行</b>：行程 450° 比一圈长。自动瞄准时目标要是在限位外面，转塔会绕另一边转过去
 *       （{@code TURRET_UNWIND_*}），屏幕"模式"会显示"绕另一边"。</li>
 * </ol>
 *
 * <p><b>操作 (gamepad1)：</b>
 * <ul>
 *   <li>左摇杆：底盘平移；右摇杆 X：底盘转向（用来走位，测预瞄）</li>
 *   <li>按住 左扳机：转塔自动瞄准（视觉 → 预瞄 → 丢失后继续转）</li>
 *   <li>LB / RB：转塔手动 向左 / 向右（LB 应该让转塔向左转，反了就翻 {@code AIM_SERVO_REVERSED}）</li>
 *   <li>A：重新归零；B：立刻停下（取消归零 / 校准）</li>
 *   <li>X：校准转速（见下）；Y：学习球门位置（转塔已归零、看得到标签时按）</li>
 *   <li>BACK：把转塔现在的位置当原点（没接开关时用）</li>
 *   <li>十字键 下：里程计清零（现在的位置和朝向变成坐标原点）；十字键 右：预瞄 开 / 关（对比用）</li>
 * </ul>
 *
 * <p><b>第一次怎么调（按顺序）：</b>
 * <ol>
 *   <li>INIT 阶段用手按一下开关，屏幕上"开关"应该变成"按下"。不对就查接线 / 翻 {@code TURRET_SWITCH_PRESSED_IS_LOW}。</li>
 *   <li>用 LB / RB 确认方向：LB 转塔向左转。反了翻 {@code AIM_SERVO_REVERSED}。</li>
 *   <li>确认 {@code TURRET_LEFT_RANGE_DEG} / {@code TURRET_RIGHT_RANGE_DEG}（从开关往左 / 往右能转多少度）。
 *       按 A 看它能不能自己找到开关（转塔离开关越近越快）。</li>
 *   <li><b>校准转速</b>：先归零（转塔停在开关上），按 X，转塔以固定偏移往右转，到右边机械尽头时再按 X，
 *       屏幕按 {@code TURRET_RIGHT_RANGE_DEG} 算出 {@code TURRET_DEG_PER_SEC_PER_OFFSET}，填进 Constants。</li>
 *   <li>测预瞄：把机器人放好按 ▶（这个位置和朝向就是坐标原点），转塔归零后，把标签放进视野，按 Y 学习球门位置，
 *       填进 {@code AIM_GOAL_X / AIM_GOAL_Y}。然后开着车绕一圈，按住左扳机——标签被挡住时转塔应该仍然指向球门。</li>
 * </ol>
 *
 * <p>估算角度靠"位置偏移 × 转速 × 时间"累加，会漂；转塔每次扫过开关就对回来。没有里程计
 * （找不到 IMU / 驱动编码器）时程序照样能归零、手动转、自动瞄准，只是没有预瞄。
 */
@TeleOp(name = "Test: Turret Home + Pre-Aim", group = "Test")
public class TurretPreAimTest extends LinearOpMode {
    private static final double AIM_TRIGGER = 0.3;
    private static final double MAX_DT_SECONDS = 0.1;
    private static final double CALIBRATION_MAX_SECONDS = 15.0;

    private final TurretTracker turret = new TurretTracker();
    private AimingSubsystem aiming;
    private Odometry odo;                  // null = 没有里程计
    private String odometryError = "";
    private DigitalChannel homeChannel;    // 开关接成 Digital Device 时有值，方便显示原始电平
    private BooleanSupplier homeSwitch;    // null = 没找到开关

    private double goalX = Constants.AIM_GOAL_X;
    private double goalY = Constants.AIM_GOAL_Y;
    private boolean goalKnown = Constants.AIM_GOAL_X != 0.0 || Constants.AIM_GOAL_Y != 0.0;
    private boolean preAimOn = true;

    private boolean calibrating;
    private double calibrationStartSeconds;
    private String calibrationResult = "";
    private String message = "";

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        AprilTagLibrary gameTags = AprilTagGameDatabase.getCurrentGameTagLibrary();
        try (AprilTagVision vision = new AprilTagVision(
                hardwareMap, AprilTagVision.DEFAULT_WEBCAM_NAME, individualTagLibrary(gameTags))) {
            aiming = new AimingSubsystem(hardwareMap, vision);
            aiming.setTargetTagId(Constants.AIM_TARGET_TAG_ID);
            aiming.setAutoPitchEnabled(false);          // 同一个舵机拿来转塔了，别让自动俯仰抢着动
            aiming.setPreAimBearingSource(this::preAimBearing);
            homeSwitch = findHomeSwitch();
            odo = createOdometry();
            // 延迟补偿：底盘在拍照后又转了多少（odo 在 aiming.periodic() 之前更新）
            aiming.setChassisHeadingSource(() -> odo != null ? odo.getHeadingDegrees() : Double.NaN);
            try {
                runTest(drive);
            } finally {
                aiming.stopServo();   // 连续旋转舵机：结束前一定要发停止位置，不然它会一直转
                drive.stop();
            }
        }
    }

    private void runTest(DriveSubsystem drive) {
        GamepadEx pad = new GamepadEx(gamepad1);
        aiming.stopServo();   // INIT 阶段先发停止位置，别让转塔自己转

        while (opModeInInit()) {
            pad.readButtons();
            aiming.periodic();   // 只刷新视觉数据，舵机不会动
            applyConfig();
            telemetry.addData("转塔开关", switchStatusText(homeSwitch != null && homeSwitch.getAsBoolean()));
            if (homeSwitch == null) {
                telemetry.addLine("⚠ 没找到开关 " + Constants.TURRET_HOME_SWITCH_NAME
                        + "：转塔不能自动归零，手动转到原点后按 BACK");
            } else {
                telemetry.addLine("用手按一下开关，上面应该变成「按下」");
            }
            telemetry.addData("瞄准舵机", aiming.hasServo()
                    ? Constants.AIM_SERVO_NAME + " OK" : "⚠ 没找到 " + Constants.AIM_SERVO_NAME);
            telemetry.addData("里程计", odo != null ? "OK" : "没有（" + odometryError + "），没有预瞄");
            telemetry.addData("转速表", speedTableText());
            telemetry.addData("摄像头看到的标签", aiming.getDetections().size());
            telemetry.addLine("按 ▶ 开始：机器人这时的位置和朝向就是坐标原点");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }

        if (odo != null) {
            odo.resetPosition();
        }
        ElapsedTime clock = new ElapsedTime();
        double lastSeconds = 0.0;
        double lastOffset = 0.0;   // 上一圈发给舵机的位置偏移，用来推算这一圈转了多少
        boolean wasHoming = false;

        if (homeSwitch != null) {
            turret.startHoming(0.0);
            message = "归零中：转塔在找开关（在正中间）";
        } else {
            message = "没接开关：手动把转塔转到原点，按 BACK";
        }

        while (opModeIsActive()) {
            pad.readButtons();
            double now = clock.seconds();
            double dt = MathUtils.clamp(now - lastSeconds, 0.0, MAX_DT_SECONDS);
            lastSeconds = now;
            applyConfig();

            boolean pressed = homeSwitch != null && homeSwitch.getAsBoolean();
            if (odo != null) {
                odo.updatePosition();
            }
            turret.update(lastOffset, dt, pressed);
            handleButtons(pad, now);

            // 底盘：用来走位测预瞄
            drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, -gamepad1.right_stick_x);

            aiming.periodic();   // 视觉 + PID + 预瞄 + 丢失后继续转，算出 getTurnPower()；这里不开舵机对准，舵机由下面统一发

            // 转塔：归零 > 校准 > 自动瞄准 / 手动（后两者要过限位）
            boolean aimHeld = gamepad1.left_trigger > AIM_TRIGGER;
            double homingOutput = turret.homingOutput(pressed, now);
            String mode;
            boolean limited = false;
            if (!Double.isNaN(homingOutput)) {
                mode = "归零中：" + homingPhaseText();
                aiming.driveServo(homingOutput);
            } else if (calibrating) {
                mode = "校准转速";
                turret.cancelUnwind();
                runCalibration(now);
            } else {
                double wanted;
                if (aimHeld) {
                    wanted = turret.planAimOutput(aimBearing(), aiming.getTurnPower(), 1.0);
                    mode = turret.isUnwinding() ? "自动瞄准：目标在限位外，绕另一边" : "自动瞄准";
                } else {
                    turret.cancelUnwind();
                    mode = "手动（LB 左 / RB 右）";
                    wanted = manualOutput(pad);
                }
                double allowed = turret.limitOutput(wanted);
                limited = wanted != 0.0 && allowed == 0.0;
                if (aimHeld && turret.isUnwinding() && allowed != 0.0) {
                    // 绕行：满速转过去，快到了再减速（不乘 AIM_SERVO_SPEED）
                    aiming.driveServoOffset(turret.unwindOffset(Constants.TURRET_UNWIND_OFFSET, aiming.getServoAimSpeed()));
                } else {
                    aiming.driveServo(allowed);   // 0 = 停
                }
            }
            if (wasHoming && !turret.isHoming()) {
                message = turret.isHomed()
                        ? "归零完成"
                        : "归零失败：没找到开关（或慢回时没回到开关）。查接线 / 舵机方向 / 调大 TURRET_HOMING_*_SECONDS，再按 A 重试";
            }
            wasHoming = turret.isHoming();
            lastOffset = aiming.getServoPosition() - aiming.getServoStopPos();

            showTelemetry(mode, limited, pressed);
            sleep(10);   // 别空转，把 CPU 留给摄像头识别
        }
    }

    // ==================== 按键 ====================

    private void handleButtons(GamepadEx pad, double now) {
        if (pad.wasJustPressed(Button.A)) {
            cancelCalibration();
            if (homeSwitch == null) {
                message = "没接开关，不能自动归零：手动转到原点后按 BACK";
            } else {
                turret.startHoming(now);
                message = "归零中：转塔在找开关（在正中间）";
            }
        }
        if (pad.wasJustPressed(Button.B)) {
            cancelCalibration();
            turret.cancelHoming();
            message = "已停止（B）";
        }
        if (pad.wasJustPressed(Button.BACK)) {
            cancelCalibration();
            turret.markHomedHere();
            message = "把转塔现在的位置当作原点（角度 = TURRET_HOME_ANGLE_DEG）";
        }
        if (pad.wasJustPressed(Button.X)) {
            toggleCalibration(now);
        }
        if (pad.wasJustPressed(Button.Y)) {
            learnGoal();
        }
        if (pad.wasJustPressed(Button.DPAD_DOWN)) {
            if (odo == null) {
                message = "没有里程计，没法清零";
            } else {
                odo.resetPosition();
                message = "里程计清零了：之前学到的球门位置作废，需要重新学习（Y）";
                goalKnown = Constants.AIM_GOAL_X != 0.0 || Constants.AIM_GOAL_Y != 0.0;
                goalX = Constants.AIM_GOAL_X;
                goalY = Constants.AIM_GOAL_Y;
            }
        }
        if (pad.wasJustPressed(Button.DPAD_RIGHT)) {
            preAimOn = !preAimOn;
            message = "预瞄 " + (preAimOn ? "开" : "关");
        }
    }

    private double manualOutput(GamepadEx pad) {
        double power = Math.abs(Constants.TURRET_MANUAL_POWER);
        double output = 0.0;
        if (pad.isDown(Button.LEFT_BUMPER)) {
            output += power;
        }
        if (pad.isDown(Button.RIGHT_BUMPER)) {
            output -= power;
        }
        return output;
    }

    // ==================== 校准转速 ====================

    private void toggleCalibration(double now) {
        if (calibrating) {
            finishCalibration(now);
            return;
        }
        if (!turret.isHomed()) {
            message = "校准前要先归零（A，或没接开关时手动转到原点按 BACK）";
            return;
        }
        calibrating = true;
        calibrationStartSeconds = now;
        calibrationResult = "";
        message = "校准中：转塔正在往右转，转到右边机械尽头时再按 X";
    }

    /** 每圈调：转塔从开关出发，以固定的位置偏移往右转。 */
    private void runCalibration(double now) {
        if (now - calibrationStartSeconds > CALIBRATION_MAX_SECONDS) {
            calibrating = false;
            aiming.stopServo();
            turret.clearHome();
            message = "校准超过 " + (int) CALIBRATION_MAX_SECONDS + " 秒自动停了：转得太慢，调大 TURRET_CAL_OFFSET 再试";
            return;
        }
        aiming.setServoPosition(aiming.getServoStopPos() - Math.abs(Constants.TURRET_CAL_OFFSET));   // 负 = 向右
    }

    private void finishCalibration(double now) {
        calibrating = false;
        aiming.stopServo();
        double seconds = now - calibrationStartSeconds;
        double k = TurretTracker.calibrateDegPerSecPerOffset(
                Constants.TURRET_RIGHT_RANGE_DEG, Constants.TURRET_CAL_OFFSET, seconds);
        calibrationResult = String.format("用了 %.2f 秒走完 %.0f°（偏移 %.3f）→ TURRET_DEG_PER_SEC_PER_OFFSET = %.0f",
                seconds, Constants.TURRET_RIGHT_RANGE_DEG, Math.abs(Constants.TURRET_CAL_OFFSET), k);
        if (homeSwitch != null) {
            turret.startHoming(now);   // 转回开关，重新归零
            message = "校准完成，转塔回开关重新归零";
        } else {
            turret.clearHome();
            message = "校准完成：手动把转塔转回原点，按 BACK";
        }
    }

    private void cancelCalibration() {
        if (calibrating) {
            calibrating = false;
            aiming.stopServo();
            turret.clearHome();   // 转塔停在半路，角度不知道了
        }
    }

    // ==================== 球门位置 / 预瞄 ====================

    private void learnGoal() {
        if (odo == null) {
            message = "没有里程计，没法学习球门位置";
        } else if (!turret.isHomed()) {
            message = "学习球门位置要先归零";
        } else if (!aiming.hasTarget()) {
            message = "摄像头没看到标签，把标签放进视野再按 Y";
        } else {
            double[] goal = GoalBearing.targetPosition(odo.getX(), odo.getY(), odo.getHeading(),
                    turret.getAngleDeg(), aiming.getBearingDegrees(), aiming.getDistanceInches());
            goalX = goal[0];
            goalY = goal[1];
            goalKnown = true;
            message = String.format("学到球门位置 X %.1f  Y %.1f，填进 AIM_GOAL_X / AIM_GOAL_Y", goalX, goalY);
        }
    }

    /** 这一圈自动瞄准要转多少度才对上（向左为正），给绕行判断用；没有依据时 NaN。 */
    private double aimBearing() {
        switch (aiming.getAimSource()) {
            case VISION:
                return aiming.getAimErrorDegrees();
            case PRE_AIM:
                return aiming.getPreAimBearingDegrees();
            default:
                return Double.NaN;
        }
    }

    /** 给 AimingSubsystem 的预瞄来源：摄像头现在朝向到球门的偏角（向左为正）；算不出来就 NaN。 */
    private double preAimBearing() {
        if (!preAimOn || calibrating || odo == null || !goalKnown || !turret.isHomed()) {
            return Double.NaN;
        }
        return GoalBearing.bearingDegrees(odo.getX(), odo.getY(), odo.getHeading(),
                goalX, goalY, turret.getAngleDeg());
    }

    // ==================== 屏幕 ====================

    private void showTelemetry(String mode, boolean limited, boolean pressed) {
        telemetry.addData("提示", message);
        if (!calibrationResult.isEmpty()) {
            telemetry.addData("上次校准", calibrationResult);
        }
        telemetry.addData("模式", mode);
        telemetry.addData("限位", limited ? "⚠ 挡住了" : "--");
        telemetry.addData("开关", switchStatusText(pressed));
        telemetry.addData("转塔", turretStatusText());
        telemetry.addData("转塔角度（估算，向左为正）", angleText());
        telemetry.addLine();

        telemetry.addData("瞄准依据", sourceText());
        telemetry.addData("视觉偏角 / 距离", aiming.hasTarget()
                ? String.format("%+.1f° / %.1f in", aiming.getBearingDegrees(), aiming.getDistanceInches())
                : "--");
        telemetry.addData("延迟补偿", aiming.hasTarget()
                ? String.format("%+.2f°（%.0f ms）", aiming.getLatencyCorrectionDegrees(), Constants.CAMERA_LATENCY_MS)
                : "--");
        double preAim = aiming.getPreAimBearingDegrees();
        telemetry.addData("预瞄", !preAimOn ? "关"
                : Double.isNaN(preAim) ? "没有（" + preAimBlockedReason() + "）"
                : String.format("球门在转塔朝向的 %+.1f°", preAim));
        telemetry.addData("PID 输出", "%+.3f", aiming.getTurnPower());
        telemetry.addLine();

        telemetry.addData("机器人位姿", odo != null
                ? String.format("x %.1f  y %.1f  朝向 %.1f°", odo.getX(), odo.getY(), odo.getHeadingDegrees())
                : "没有里程计：" + odometryError);
        telemetry.addData("球门位置", goalKnown ? String.format("X %.1f  Y %.1f", goalX, goalY) : "未设置（按 Y 学习）");
        telemetry.addLine("LT 自动瞄准 | LB/RB 手动 | A 归零 B 停 X 校准 Y 学球门 BACK 原点 | 下=里程计清零 右=预瞄开关");
        telemetry.update();
    }

    private String preAimBlockedReason() {
        if (odo == null) {
            return "没有里程计";
        }
        if (!goalKnown) {
            return "球门位置未设置";
        }
        if (calibrating) {
            return "校准中";
        }
        if (!turret.isHomed()) {
            return "转塔没归零";
        }
        return "算不出来";
    }

    private String sourceText() {
        switch (aiming.getAimSource()) {
            case VISION:
                return "视觉";
            case PRE_AIM:
                return "预瞄（里程计）";
            case LOST_HOLD:
                return "丢失后继续转";
            default:
                return "无";
        }
    }

    private String switchStatusText(boolean pressed) {
        if (homeSwitch == null) {
            return "没接";
        }
        String raw = homeChannel != null ? "（原始电平 " + homeChannel.getState() + "）" : "";
        return (pressed ? "按下" : "松开") + raw;
    }

    private String homingPhaseText() {
        switch (turret.getHomingPhase()) {
            case SETTLE:
                return "碰到开关，停稳检查";
            case CREEP:
                return "冲过头了，慢慢回去";
            default:
                return "快速找开关";
        }
    }

    private String speedTableText() {
        if (turret.config.speedTable != null) {
            return turret.config.speedTable.size() + " 档，来自" + TurretSpeedFile.lastSource();
        }
        return TurretSpeedFile.lastSource();
    }

    private String turretStatusText() {
        if (turret.isHoming()) {
            return "归零中（" + homingPhaseText() + "）";
        }
        if (turret.hasHomingFailed()) {
            return "归零失败（超时）";
        }
        return turret.isHomed() ? "已归零" : "未归零";
    }

    private String angleText() {
        if (!turret.isHomed()) {
            return "未知（先归零）";
        }
        String text = String.format("%+.1f°（行程 %.0f° ~ %.0f°）",
                turret.getAngleDeg(), turret.minAngleDeg(), turret.maxAngleDeg());
        if (turret.isUnwinding()) {
            text += String.format("，绕行去 %+.0f°", turret.getUnwindGoalDeg());
        }
        return text;
    }

    // ==================== 硬件 / 配置 ====================

    /** 把 Constants 里的转塔参数抄进 tracker，这样在 Dashboard 里改了马上生效。 */
    private void applyConfig() {
        TurretTracker.Config c = turret.config;
        c.homeAngleDeg = Constants.TURRET_HOME_ANGLE_DEG;
        c.homeDirection = Constants.TURRET_HOME_DIRECTION > 0 ? 1 : -1;
        c.leftRangeDeg = Constants.TURRET_LEFT_RANGE_DEG;
        c.rightRangeDeg = Constants.TURRET_RIGHT_RANGE_DEG;
        c.degPerSecPerOffset = Constants.TURRET_DEG_PER_SEC_PER_OFFSET;
        c.speedTable = Constants.TURRET_USE_SPEED_TABLE ? aiming.getTurretSpeedTable() : null;
        c.deadbandOffset = Constants.TURRET_DEADBAND_OFFSET;
        c.homingOutput = Constants.TURRET_HOMING_POWER;
        c.homingSlowOutput = Constants.TURRET_HOMING_SLOW_POWER;
        c.homingSettleSeconds = Constants.TURRET_HOMING_SETTLE_SECONDS;
        c.homingSlowTimeoutSeconds = Constants.TURRET_HOMING_SLOW_TIMEOUT_SECONDS;
        c.homingTimeoutSeconds = Constants.TURRET_HOMING_TIMEOUT_SECONDS;
        c.softLimitEnabled = Constants.TURRET_SOFT_LIMIT_ENABLED;
        c.unwindEnabled = Constants.TURRET_UNWIND_ENABLED;
        c.unwindMarginDeg = Constants.TURRET_UNWIND_MARGIN_DEG;
        c.unwindArriveDeg = Constants.TURRET_UNWIND_ARRIVE_DEG;
        c.unwindSlowdownDeg = Constants.TURRET_UNWIND_SLOWDOWN_DEG;
    }

    /** 开关可以配置成 Digital Device，也可以配置成 REV Touch Sensor，两种都认。 */
    private BooleanSupplier findHomeSwitch() {
        String name = Constants.TURRET_HOME_SWITCH_NAME;
        DigitalChannel channel = hardwareMap.tryGet(DigitalChannel.class, name);
        if (channel != null) {
            channel.setMode(DigitalChannel.Mode.INPUT);
            homeChannel = channel;
            // COM→GND、NO→信号：按下读到 false；接反了的话 TURRET_SWITCH_PRESSED_IS_LOW 设成 false。
            return () -> channel.getState() != Constants.TURRET_SWITCH_PRESSED_IS_LOW;
        }
        TouchSensor touch = hardwareMap.tryGet(TouchSensor.class, name);
        if (touch != null) {
            return touch::isPressed;
        }
        return null;
    }

    /** 和 MyAuto 一样：优先用死轮，没有就用驱动轮编码器，航向都来自 Hub 的 IMU。拿不到就没有预瞄。 */
    private Odometry createOdometry() {
        try {
            RobotIMU imu = new RobotIMU(hardwareMap);
            return Odometry.withDriveEncoderFallback(hardwareMap, imu::getHeadingRadians);
        } catch (RuntimeException error) {
            odometryError = String.valueOf(error.getMessage());
            return null;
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
}
