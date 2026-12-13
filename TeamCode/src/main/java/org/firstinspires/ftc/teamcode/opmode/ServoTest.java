package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.input.GamepadEx;
import org.firstinspires.ftc.teamcode.input.GamepadEx.Button;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;

/**
 * 测试：舵机。
 *
 * <p>自动列出 Robot Controller 配置里的<b>所有</b>舵机（普通舵机 + 连续旋转舵机），不用改代码。
 * 用它找出每个位置对应的数字（比如爪子"开"是 0.62、"关"是 0.35），再填到 Constants 里。
 *
 * <p>按键 (gamepad1)：
 * <ul>
 *   <li>LB / RB：上一个 / 下一个舵机</li>
 *   <li>普通舵机：十字键 上/下 = ±0.01（微调），右/左 = ±0.05（粗调），左摇杆上下 = 连续调，Y = 回中 0.5</li>
 *   <li>连续旋转舵机 (CRServo)：左摇杆上下 = 转速，松手就停</li>
 * </ul>
 *
 * <p>普通舵机没有位置反馈，程序不知道它开机时在哪：第一次按键前不会发指令（舵机不动），
 * 第一次按键会从 0.5 开始算，所以舵机可能先"跳"一下。装在机构上测时，先按 Y 回中最安全。
 */
@TeleOp(name = "Test: Servo", group = "Calibration")
public class ServoTest extends LinearOpMode {
    private static final double FINE_STEP = 0.01;
    private static final double COARSE_STEP = 0.05;
    private static final double STICK_RATE = 0.5;     // 摇杆推满时，每秒走多少位置
    private static final double STICK_DEADZONE = 0.1;
    private static final double START_POSITION = 0.5;

    @Override
    public void runOpMode() {
        List<Entry> entries = findServos();
        GamepadEx pad = new GamepadEx(gamepad1);
        LoopDiagnostics loop = new LoopDiagnostics();
        try {
            if (entries.isEmpty()) {
                telemetry.addLine("配置里没有找到任何舵机。先在 Robot Controller 配置里加上舵机。");
            } else {
                telemetry.addData("找到舵机", entries.size());
                for (Entry e : entries) {
                    telemetry.addLine("  " + e.label());
                }
                telemetry.addLine("按 ▶ START 开始。第一次按键前舵机不会动。");
            }
            telemetry.update();

            waitForStart();
            if (isStopRequested() || entries.isEmpty()) {
                return;
            }

            int selected = 0;
            long lastNanos = System.nanoTime();
            while (opModeIsActive()) {
                loop.begin();
                pad.readButtons();
                long now = System.nanoTime();
                double dt = (now - lastNanos) / 1e9;
                lastNanos = now;

                // 切换舵机：切走之前先把 CR 舵机停下，免得它一直转
                if (pad.wasJustPressed(Button.RIGHT_BUMPER) || pad.wasJustPressed(Button.LEFT_BUMPER)) {
                    entries.get(selected).stopIfContinuous();
                    int step = pad.wasJustPressed(Button.RIGHT_BUMPER) ? 1 : -1;
                    selected = (selected + step + entries.size()) % entries.size();
                }

                Entry current = entries.get(selected);
                double stick = -pad.leftStickY();               // 摇杆上推是负数，取反后上推为正
                if (Math.abs(stick) < STICK_DEADZONE) stick = 0.0;

                if (current.servo != null) {
                    double delta = 0.0;
                    if (pad.wasJustPressed(Button.DPAD_UP))    delta += FINE_STEP;
                    if (pad.wasJustPressed(Button.DPAD_DOWN))  delta -= FINE_STEP;
                    if (pad.wasJustPressed(Button.DPAD_RIGHT)) delta += COARSE_STEP;
                    if (pad.wasJustPressed(Button.DPAD_LEFT))  delta -= COARSE_STEP;
                    delta += stick * STICK_RATE * dt;

                    if (pad.wasJustPressed(Button.Y)) {
                        current.setPosition(START_POSITION);
                    } else if (delta != 0.0) {
                        double base = current.commanded ? current.position : START_POSITION;
                        current.setPosition(base + delta);
                    }
                } else {
                    current.crServo.setPower(stick);
                    current.power = stick;
                }

                telemetry.addData("舵机", "%d/%d  %s", selected + 1, entries.size(), current.label());
                if (current.servo != null) {
                    telemetry.addData("位置", current.commanded
                            ? String.format("%.3f", current.position) : "未发送（按键后才会动）");
                    telemetry.addLine("十字键 上/下 ±0.01  右/左 ±0.05  左摇杆 连续调  Y 回中");
                } else {
                    telemetry.addData("转速", "%.2f", current.power);
                    telemetry.addLine("左摇杆上下控制转速，松手停");
                }
                telemetry.addLine("LB / RB 切换舵机");
                telemetry.addLine();
                for (Entry e : entries) {
                    telemetry.addLine((e == current ? "▶ " : "  ") + e.label() + "  " + e.status());
                }
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            for (Entry e : entries) {
                e.stopIfContinuous();
            }
        }
    }

    /** 从配置里收集所有舵机，按名字排序，保证每次顺序一样。 */
    private List<Entry> findServos() {
        List<Entry> entries = new ArrayList<>();
        for (Servo s : hardwareMap.getAll(Servo.class)) {
            entries.add(new Entry(nameOf(s), s, null));
        }
        for (CRServo s : hardwareMap.getAll(CRServo.class)) {
            entries.add(new Entry(nameOf(s), null, s));
        }
        Collections.sort(entries, (a, b) -> a.name.compareTo(b.name));
        return entries;
    }

    private String nameOf(HardwareDevice device) {
        Iterator<String> names = hardwareMap.getNamesOf(device).iterator();
        return names.hasNext() ? names.next() : device.getDeviceName();
    }

    /** 一个舵机：servo 和 crServo 只有一个不是 null。 */
    private static final class Entry {
        final String name;
        final Servo servo;
        final CRServo crServo;
        double position = START_POSITION;
        boolean commanded;
        double power;

        Entry(String name, Servo servo, CRServo crServo) {
            this.name = name;
            this.servo = servo;
            this.crServo = crServo;
        }

        void setPosition(double target) {
            position = MathUtils.clamp(target, 0.0, 1.0);
            commanded = true;
            servo.setPosition(position);
        }

        void stopIfContinuous() {
            if (crServo != null) {
                crServo.setPower(0.0);
                power = 0.0;
            }
        }

        String label() {
            return name + (servo != null ? " (Servo)" : " (CRServo)");
        }

        String status() {
            if (servo != null) {
                return commanded ? String.format("%.3f", position) : "—";
            }
            return String.format("转速 %.2f", power);
        }
    }
}
