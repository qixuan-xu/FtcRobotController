package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystemForPrimeRobot;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.LoopDiagnostics;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * 测试：Shooter 转速 + 转速闭环 PIDF 调参。
 *
 * <p>边转边用十字键调目标转速，看实际转速跟不跟得上、送球打出去远不远，找到最合适的数，
 * 再填到 {@code Constants.SHOOTER_TARGET_RPM}。再用手柄调电机控制器里转速闭环的 P / I / D / F，
 * 让飞轮又快又稳地到速、打球后又快又稳地恢复。这里调的数<b>只在这个 OpMode 里有效</b>，不会改 Constants。
 *
 * <p><b>按 ▶ 之前（INIT 阶段）：量 ticks/圈。</b>电机不通电，可以用手自由转。在飞轮上做个记号，
 * 按 X 清零，用手把<b>飞轮</b>慢慢转整一圈回到记号，屏幕上的 ticks 就是
 * {@code Constants.SHOOTER_TICKS_PER_REV}（电机减速箱和外部齿轮/皮带都已经算进去了）。
 * 转 5 圈再除以 5 更准。
 *
 * <p>按 ▶ 之后，按键 (gamepad1)：
 * <ul>
 *   <li>RB：开 / 关飞轮（关的时候刹车），和主机器人 TeleOp 一样</li>
 *   <li>十字键 上/下：±10 RPM（微调）；右/左：±100 RPM（粗调）。转着的时候改，马上生效</li>
 *   <li>X：目标转速回到 Constants 里的值</li>
 *   <li>按住 Y 进球（送球去打），按住 B 吐球，和主机器人 TeleOp 一样；没配置进料电机就跳过</li>
 * </ul>
 *
 * <p><b>调 PIDF：</b>
 * <ul>
 *   <li>A：切换选中的项 P → I → D → F → P …（屏幕上 [ ] 括起来的就是选中的）</li>
 *   <li>按住 LB + 十字键 上/下：选中项微调；右/左：粗调（这时十字键不再改 RPM）</li>
 *   <li>按住 LB + X：PIDF 回到刚进来时的值</li>
 *   <li>BACK：清统计（量打球掉速：先让飞轮到速，按 BACK，再按住 Y 送球，看「到速后最低」）</li>
 * </ul>
 * 每次改目标转速 / 改 PIDF / 开飞轮，统计（到速用时、最高、到速后最低）自动清零重新记。
 * 如果连着 FTC Dashboard，还会画 target_rpm / actual_rpm 曲线，看过冲和震荡最直观。
 *
 * <p><b>调的顺序：</b>① 先把 P、I、D 都调到 0，只调 F，让实际转速稳在目标附近（略低一点没关系）；
 * ② 加 P 补上剩下的差、加快响应，加到刚开始震荡就退回一点；③ 还有稳态误差再加一点点 I；
 * ④ 过冲 / 震荡压不住再加一点 D。调好后把四个数填到 {@code Constants.SHOOTER_PIDF_P/I/D/F}，
 * 并把 {@code SHOOTER_USE_CUSTOM_PIDF} 改成 true。
 *
 * <p>需要 {@code Constants.SHOOTER_USE_VELOCITY = true}（接了编码器）；固定功率模式下调转速和 PIDF 都没用。
 *
 * <p><b>已合并</b>进 {@link AimShooterTuningTest}（"Test: Aim + Shooter Tuning"），那边调法一样，
 * 只是按键改成了统一的"A/X 选项 + 十字键改"。这个旧版本先用 {@code @Disabled} 从 Driver Station 列表里藏起来，
 * 确认不要了可以直接删。
 */
@Disabled
@TeleOp(name = "Test: Shooter Speed", group = "Test")
public class ShooterSpeedTest extends LinearOpMode {
    private static final double FINE_STEP_RPM = 10;
    private static final double COARSE_STEP_RPM = 100;
    private static final double MAX_RPM = 6000;   // goBILDA 裸电机空载最高约 6000 RPM

    // PIDF 调参：P I D F 的微调 / 粗调步长（P 的数通常比较大，步长也大一点）
    private static final String[] PIDF_NAMES = {"P", "I", "D", "F"};
    private static final double[] PIDF_FINE_STEP = {0.5, 0.1, 0.1, 0.1};
    private static final double[] PIDF_COARSE_STEP = {5, 1, 1, 1};

    private static final Button PIDF_MODIFIER = Button.LEFT_BUMPER; // 按住：十字键改 PIDF，X 恢复 PIDF
    private static final Button PIDF_SELECT = Button.A;             // 切换选中的 P/I/D/F
    private static final Button STATS_RESET = Button.BACK;          // 清统计

    @Override
    public void runOpMode() {
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystemForPrimeRobot intake = tryCreateIntake();
        GamepadEx pad = new GamepadEx(gamepad1);
        Toggle spinning = new Toggle(false);
        LoopDiagnostics loop = new LoopDiagnostics();
        double targetRpm = Constants.SHOOTER_TARGET_RPM;

        // PIDF：initialPidf 是刚进来时电机里的值（默认值或 Constants 里的自定义值），pidf 是现在调的
        PIDFCoefficients hub = shooter.getVelocityPIDF();
        double[] initialPidf = {hub.p, hub.i, hub.d, hub.f};
        double[] pidf = initialPidf.clone();
        int selected = 0;

        // 统计：看到速快不快、过不过冲、打球掉多少
        ElapsedTime statsTimer = new ElapsedTime();
        double readySeconds = -1;       // 第一次进入容差带用了多久，-1 = 还没到
        double peakRpm = 0;             // 统计开始后的最高转速（减目标 = 过冲）
        double dipRpm = Double.NaN;     // 第一次到速之后的最低转速（打球掉速）
        boolean wasOn = false;
        double lastTargetRpm = targetRpm;

        // Dashboard 画曲线（没连 Dashboard 也不影响）
        FtcDashboard dashboard = FtcDashboard.getInstance();
        Telemetry dash = dashboard != null ? dashboard.getTelemetry() : null;

        try {
            // INIT 阶段：松开电机，用手转飞轮量 ticks/圈
            shooter.releaseForHandTurning();
            int zero = shooter.getEncoderPosition();
            while (opModeInInit()) {
                pad.readButtons();
                if (pad.wasJustPressed(Button.X)) {
                    zero = shooter.getEncoderPosition();
                }
                int ticks = shooter.getEncoderPosition() - zero;

                telemetry.addLine("【量 ticks/圈】电机没通电，可以用手转");
                telemetry.addLine("飞轮上做个记号 → 按 X 清零 → 用手把飞轮转整一圈回到记号");
                telemetry.addData("ticks（从清零算起）", "%d", ticks);
                telemetry.addData("按现在的 Constants 算", "%.2f 圈（SHOOTER_TICKS_PER_REV = %d）",
                        Math.abs(ticks) / (double) Constants.SHOOTER_TICKS_PER_REV,
                        Constants.SHOOTER_TICKS_PER_REV);
                telemetry.addLine("转一圈显示 1.00 圈 = Constants 对了；不对就把上面的 ticks 填进去");
                telemetry.addLine("（转 5 圈再除以 5 更准，正负号不用管）");
                telemetry.addLine();
                telemetry.addData("起始目标转速", "%.0f RPM（来自 Constants）", targetRpm);
                telemetry.addData("起始 PIDF", pidfText(initialPidf, -1)
                        + (Constants.SHOOTER_USE_CUSTOM_PIDF ? "（Constants 自定义）" : "（电机默认）"));
                if (!Constants.SHOOTER_USE_VELOCITY) {
                    telemetry.addLine("⚠ SHOOTER_USE_VELOCITY = false：固定功率模式，调转速 / PIDF 不起作用");
                }
                if (intake == null) {
                    telemetry.addLine("没找到进料电机 intakeMotor1/2，只测飞轮，不能送球");
                }
                telemetry.addLine("量完按 ▶ START 开始测转速，再按 RB 让飞轮转起来");
                telemetry.update();
            }
            if (isStopRequested()) {
                return;
            }

            while (opModeIsActive()) {
                loop.begin();
                pad.readButtons();

                boolean pidfMode = pad.isDown(PIDF_MODIFIER);
                boolean pidfChanged = false;

                if (pad.wasJustPressed(PIDF_SELECT)) {
                    selected = (selected + 1) % PIDF_NAMES.length;
                }

                if (pidfMode) {
                    // 按住 LB：十字键调选中的 PIDF 项，X 恢复
                    double delta = 0;
                    if (pad.wasJustPressed(Button.DPAD_UP))    delta += PIDF_FINE_STEP[selected];
                    if (pad.wasJustPressed(Button.DPAD_DOWN))  delta -= PIDF_FINE_STEP[selected];
                    if (pad.wasJustPressed(Button.DPAD_RIGHT)) delta += PIDF_COARSE_STEP[selected];
                    if (pad.wasJustPressed(Button.DPAD_LEFT))  delta -= PIDF_COARSE_STEP[selected];
                    if (delta != 0) {
                        // 四舍五入到 3 位小数，免得 0.1 加多了出现 3.0000000000000004
                        pidf[selected] = Math.round(Math.max(0, pidf[selected] + delta) * 1000) / 1000.0;
                        pidfChanged = true;
                    }
                    if (pad.wasJustPressed(Button.X)) {
                        pidf = initialPidf.clone();
                        pidfChanged = true;
                    }
                } else {
                    // 调目标转速
                    if (pad.wasJustPressed(Button.DPAD_UP))    targetRpm += FINE_STEP_RPM;
                    if (pad.wasJustPressed(Button.DPAD_DOWN))  targetRpm -= FINE_STEP_RPM;
                    if (pad.wasJustPressed(Button.DPAD_RIGHT)) targetRpm += COARSE_STEP_RPM;
                    if (pad.wasJustPressed(Button.DPAD_LEFT))  targetRpm -= COARSE_STEP_RPM;
                    if (pad.wasJustPressed(Button.X))          targetRpm = Constants.SHOOTER_TARGET_RPM;
                    targetRpm = MathUtils.clamp(targetRpm, 0, MAX_RPM);
                }

                // 只在真的改了才写硬件；固定功率模式写了也没用，跳过
                if (pidfChanged && Constants.SHOOTER_USE_VELOCITY) {
                    shooter.setVelocityPIDF(pidf[0], pidf[1], pidf[2], pidf[3]);
                }

                // RB 开 / 关，关的时候刹车
                boolean on = spinning.update(pad.wasJustPressed(Controls.START_SHOOTER));
                if (on) {
                    shooter.startShooter(targetRpm);
                } else {
                    shooter.brake();
                }

                // 开关 / 目标 / PIDF 一变，或者按了 BACK，统计重新记
                if (on != wasOn || targetRpm != lastTargetRpm || pidfChanged
                        || pad.wasJustPressed(STATS_RESET)) {
                    statsTimer.reset();
                    readySeconds = -1;
                    peakRpm = 0;
                    dipRpm = Double.NaN;
                }
                wasOn = on;
                lastTargetRpm = targetRpm;

                // 送球
                if (intake != null) {
                    if (pad.isDown(Controls.INTAKE_IN)) {
                        intake.intake();
                    } else if (pad.isDown(Controls.INTAKE_OUT)) {
                        intake.outtake();
                    } else {
                        intake.stop();
                    }
                }

                double rpm = shooter.getRpm();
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

                double ticksPerRpm = Constants.SHOOTER_TICKS_PER_REV / 60.0;
                telemetry.addData("飞轮", on ? "ON 转" : "OFF 刹车");
                telemetry.addData("目标转速", "%.0f RPM", targetRpm);
                telemetry.addData("实际转速", "%.0f RPM", rpm);
                // 关着的时候也保留这几行（显示 --），屏幕不跳
                telemetry.addData("差值", on ? String.format("%+.0f RPM", rpm - targetRpm) : "--");
                telemetry.addData("状态", !on ? "--" : shooter.isReady() ? "READY 可以送球" : "还没到速");
                telemetry.addData("到速用时", on && readySeconds >= 0 ? String.format("%.2f s", readySeconds) : "--");
                telemetry.addData("最高转速 / 过冲", on
                        ? String.format("%.0f / %+.0f RPM", peakRpm, peakRpm - targetRpm) : "--");
                telemetry.addData("到速后最低（打球掉速）", on && !Double.isNaN(dipRpm)
                        ? String.format("%.0f RPM（%+.0f）", dipRpm, dipRpm - targetRpm) : "--");
                telemetry.addData("ticks/s 目标 / 实际", "%.0f / %.0f",
                        targetRpm * ticksPerRpm, shooter.getEncoderTicksPerSecond());
                telemetry.addData("电池", "%.2f V", batteryVoltage());
                telemetry.addLine();
                telemetry.addData(pidfMode ? "PIDF ★ 十字键正在调 " + PIDF_NAMES[selected] : "PIDF（[ ] = 选中）",
                        pidfText(pidf, selected));
                telemetry.addLine("A 切换 P/I/D/F  按住 LB + 十字键 上/下 微调 右/左 粗调  LB+X 恢复  BACK 清统计");
                telemetry.addLine("RB 开/关  十字键 上/下 ±10 RPM  右/左 ±100 RPM  X 回到默认");
                telemetry.addLine(intake != null ? "按住 Y 送球，按住 B 吐球" : "（没有进料电机，不能送球）");
                telemetry.addData("调好后填到 Constants.SHOOTER_TARGET_RPM", "%.0f", targetRpm);
                telemetry.addData("调好后填到 Constants.SHOOTER_PIDF_P/I/D/F",
                        "%.2f / %.2f / %.2f / %.2f（再把 SHOOTER_USE_CUSTOM_PIDF 改成 true）",
                        pidf[0], pidf[1], pidf[2], pidf[3]);
                if (!Constants.SHOOTER_USE_VELOCITY) {
                    telemetry.addLine("⚠ 固定功率模式，调转速 / PIDF 不起作用");
                }
                loop.addTo(telemetry);
                telemetry.update();

                if (dash != null) {
                    dash.addData("target_rpm", on ? targetRpm : 0);
                    dash.addData("actual_rpm", rpm);
                    dash.update();
                }
            }
        } finally {
            shooter.stop();
            if (intake != null) {
                intake.stop();
            }
        }
    }

    /** "P=10.00  [I=3.00]  D=0.00  F=12.00"，selected 那一项用 [ ] 括起来（-1 = 都不括）。 */
    private static String pidfText(double[] pidf, int selected) {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < PIDF_NAMES.length; i++) {
            String term = String.format("%s=%.2f", PIDF_NAMES[i], pidf[i]);
            if (i > 0) {
                sb.append("  ");
            }
            sb.append(i == selected ? "[" + term + "]" : term);
        }
        return sb.toString();
    }

    /** 进料电机没配置也能只测飞轮。 */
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
}
