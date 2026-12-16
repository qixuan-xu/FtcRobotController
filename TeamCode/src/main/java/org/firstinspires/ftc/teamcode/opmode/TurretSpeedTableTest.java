package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.input.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.subsystem.TurretSpeedCalibrator;
import org.firstinspires.ftc.teamcode.subsystem.TurretSpeedTable;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.TurretSpeedFile;

import java.io.IOException;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * 测试：测转塔转速表（每个舵机偏移下转塔每秒转多少度，左右分开）。
 *
 * <p><b>⚠ 开始前把转塔上的线拔掉</b>，让转塔可以一直整圈转。微动开关每圈压一次，相邻两次之间正好 360°，
 * 所以测出来的转速不靠估算。测完自动存到 {@code /sdcard/FIRST/turret_speed_table.csv}，
 * "Test: Turret Home + Pre-Aim" 和瞄准的延迟补偿启动时会读它，替代单一的 {@code TURRET_DEG_PER_SEC_PER_OFFSET}。
 *
 * <p>流程：按 ▶ 自动开始。先向左从快到慢测 {@link #OFFSETS} 里每一档，再向右测一遍。
 * Axon MAX + 5:1：满速（0.5）转塔一圈大约 4 秒，0.03 一圈大约 60 秒，全部测完大约 9–10 分钟。
 * 同方向换档时直接从上一档结束那次压开关开始数，不用每档再等一圈。
 * 某档 90 秒内没压到开关、或压到后 90 秒一圈都没转完就记 0（死区），更慢的直接跳过。
 *
 * <p><b>操作 (gamepad1)：</b> B 立刻停；A 从头重测。
 *
 * <p>注意：表是相对 {@code AIM_SERVO_STOP_POS} 测的，改了停止位置要重测；电池电量也会影响一点转速，
 * 尽量用充满的电池测。
 */
@TeleOp(name = "Test: Turret Speed Table", group = "Test")
public class TurretSpeedTableTest extends LinearOpMode {
    /**
     * 要测的舵机位置偏移（离停止位置多远，位置 = 停止位置 ± 偏移）。0.03–0.20 是平时瞄准、归零用的
     * （AIM_SERVO_SPEED 0.2 → 最大 0.2），0.3 / 0.5 是绕行满速用的（0.5 = 位置 0.0 / 1.0，满速）。
     * 不测比 0.03 更小的：driveServo 至少发 AIM_SERVO_MIN_OFFSET（0.03），更小的偏移根本用不到。
     * 改了 AIM_SERVO_MIN_OFFSET 的话，最小一档跟着改。
     */
    private static final double[] OFFSETS = {0.03, 0.04, 0.05, 0.06, 0.08, 0.10, 0.12, 0.15, 0.20, 0.30, 0.50};

    private Servo servo;
    private DigitalChannel homeChannel;
    private BooleanSupplier homeSwitch;
    private final TurretSpeedCalibrator calibrator = new TurretSpeedCalibrator(OFFSETS);
    private String message = "";
    private boolean saved;

    @Override
    public void runOpMode() {
        servo = hardwareMap.tryGet(Servo.class, Constants.AIM_SERVO_NAME);
        if (servo != null && Constants.AIM_SERVO_REVERSED) {
            servo.setDirection(Servo.Direction.REVERSE);
        }
        homeSwitch = findHomeSwitch();
        try {
            runTest();
        } finally {
            stopServo();   // 连续旋转舵机：结束前一定要发停止位置
        }
    }

    private void runTest() {
        GamepadEx pad = new GamepadEx(gamepad1);
        stopServo();
        TurretSpeedTable existing = TurretSpeedFile.load();

        while (opModeInInit()) {
            telemetry.addLine("⚠ 先把转塔上的线拔掉，确认转塔可以一直整圈转！");
            telemetry.addData("瞄准舵机", servo != null ? Constants.AIM_SERVO_NAME + " OK" : "⚠ 没找到 " + Constants.AIM_SERVO_NAME);
            telemetry.addData("转塔开关", switchText(isPressed()));
            telemetry.addLine(homeSwitch == null ? "⚠ 没找到开关 " + Constants.TURRET_HOME_SWITCH_NAME + "，测不了"
                    : "用手按一下开关，上面应该变成「按下」");
            telemetry.addData("机器人上已有的转速表", existing != null ? existing.size() + " 档（测完会覆盖）" : "没有");
            telemetry.addLine("按 ▶ 自动开始：先向左从快到慢，再向右。B 停，A 重测");
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        if (servo == null || homeSwitch == null) {
            while (opModeIsActive()) {
                telemetry.addLine("缺舵机或开关，测不了。查 Robot Controller 配置里的名字。");
                telemetry.update();
                sleep(50);
            }
            return;
        }

        ElapsedTime clock = new ElapsedTime();
        calibrator.start(clock.seconds());
        message = "测量中";

        while (opModeIsActive()) {
            pad.readButtons();
            double now = clock.seconds();
            boolean pressed = isPressed();

            if (pad.wasJustPressed(Button.B) && calibrator.isRunning()) {
                calibrator.abort();
                message = "已停止（B）。按 A 从头重测";
            }
            if (pad.wasJustPressed(Button.A)) {
                calibrator.start(now);
                saved = false;
                message = "从头重测";
            }

            double offset = calibrator.update(pressed, now);
            setOffset(offset);

            if (calibrator.isDone() && !saved) {
                saved = true;
                saveTable();
            }

            showTelemetry(now, pressed, offset);
            // 不开摄像头，循环很快，开关压下的那一下不会漏掉
        }
    }

    private void saveTable() {
        TurretSpeedTable table = calibrator.table();
        RobotLog.ii("TurretSpeedTable", "\n" + table.format());
        try {
            TurretSpeedFile.save(table);
            message = "测完了，已存到 " + TurretSpeedFile.file() + "。可以把线插回去了";
        } catch (IOException error) {
            message = "测完了但存不了文件：" + error.getMessage() + "（表在下面，也写进了 RobotLog）";
        }
    }

    private void showTelemetry(double now, boolean pressed, double offset) {
        telemetry.addData("提示", message);
        telemetry.addData("开关", switchText(pressed));
        if (calibrator.isRunning()) {
            telemetry.addData("进度", "第 %d / %d 档：%s 偏移 %.3f",
                    calibrator.getStepNumber(), calibrator.getStepCount(),
                    offset > 0 ? "向左" : offset < 0 ? "向右" : "换方向，停一下", Math.abs(offset));
            telemetry.addData("这档", phaseText(now));
        }
        if (!calibrator.getLastResult().isEmpty()) {
            telemetry.addData("上一档", calibrator.getLastResult());
        }
        telemetry.addLine();
        telemetry.addLine("偏移    向左°/s   向右°/s");
        TurretSpeedTable table = calibrator.table();
        for (int i = 0; i < table.size(); i++) {
            telemetry.addLine(String.format(Locale.US, "%.3f   %7.1f   %7.1f",
                    table.offsetAt(i), table.leftAt(i), table.rightAt(i)));
        }
        telemetry.addLine("（没测到的档显示 0）  B 停 | A 重测");
        telemetry.update();
    }

    private String phaseText(double now) {
        switch (calibrator.getPhase()) {
            case PAUSE:
                return "换方向前停一下";
            case SPIN_UP:
                return "转起来，等速度稳定";
            case WAIT_FIRST_EDGE:
                return String.format(Locale.US, "等第一次压到开关（%.0f / %.0f 秒）",
                        calibrator.getStepSeconds(now), calibrator.settings.stepTimeoutSeconds);
            case MEASURE:
                return String.format(Locale.US, "数圈：%d 圈，%.1f / %.0f 秒",
                        calibrator.getRevolutions(), calibrator.getMeasuredSeconds(now),
                        calibrator.settings.stepTimeoutSeconds);
            default:
                return "--";
        }
    }

    // ==================== 硬件 ====================

    private void setOffset(double offset) {
        double position = Constants.AIM_SERVO_STOP_POS + offset;
        servo.setPosition(MathUtils.clamp(position, Constants.AIM_SERVO_MIN_POS, Constants.AIM_SERVO_MAX_POS));
    }

    private void stopServo() {
        if (servo != null) {
            servo.setPosition(Constants.AIM_SERVO_STOP_POS);
        }
    }

    private boolean isPressed() {
        return homeSwitch != null && homeSwitch.getAsBoolean();
    }

    private String switchText(boolean pressed) {
        if (homeSwitch == null) {
            return "没接";
        }
        String raw = homeChannel != null ? "（原始电平 " + homeChannel.getState() + "）" : "";
        return (pressed ? "按下" : "松开") + raw;
    }

    /** 和 "Test: Turret Home + Pre-Aim" 一样：Digital Device 或 REV Touch Sensor 都认。 */
    private BooleanSupplier findHomeSwitch() {
        String name = Constants.TURRET_HOME_SWITCH_NAME;
        DigitalChannel channel = hardwareMap.tryGet(DigitalChannel.class, name);
        if (channel != null) {
            channel.setMode(DigitalChannel.Mode.INPUT);
            homeChannel = channel;
            return () -> channel.getState() != Constants.TURRET_SWITCH_PRESSED_IS_LOW;
        }
        TouchSensor touch = hardwareMap.tryGet(TouchSensor.class, name);
        if (touch != null) {
            return touch::isPressed;
        }
        return null;
    }
}
