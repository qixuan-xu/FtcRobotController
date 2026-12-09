package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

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
 * 测试：Shooter 转速。
 *
 * <p>边转边用十字键调目标转速，看实际转速跟不跟得上、送球打出去远不远，找到最合适的数，
 * 再填到 {@code Constants.SHOOTER_TARGET_RPM}。这里调的数<b>只在这个 OpMode 里有效</b>，不会改 Constants。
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
 * <p>需要 {@code Constants.SHOOTER_USE_VELOCITY = true}（接了编码器）；固定功率模式下调转速没用。
 */
@TeleOp(name = "Test: Shooter Speed", group = "Test")
public class ShooterSpeedTest extends LinearOpMode {
    private static final double FINE_STEP_RPM = 10;
    private static final double COARSE_STEP_RPM = 100;
    private static final double MAX_RPM = 6000;   // goBILDA 裸电机空载最高约 6000 RPM

    @Override
    public void runOpMode() {
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        IntakeSubsystemForPrimeRobot intake = tryCreateIntake();
        GamepadEx pad = new GamepadEx(gamepad1);
        Toggle spinning = new Toggle(false);
        LoopDiagnostics loop = new LoopDiagnostics();
        double targetRpm = Constants.SHOOTER_TARGET_RPM;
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
                if (!Constants.SHOOTER_USE_VELOCITY) {
                    telemetry.addLine("⚠ SHOOTER_USE_VELOCITY = false：固定功率模式，调转速不起作用");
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

                // 调目标转速
                if (pad.wasJustPressed(Button.DPAD_UP))    targetRpm += FINE_STEP_RPM;
                if (pad.wasJustPressed(Button.DPAD_DOWN))  targetRpm -= FINE_STEP_RPM;
                if (pad.wasJustPressed(Button.DPAD_RIGHT)) targetRpm += COARSE_STEP_RPM;
                if (pad.wasJustPressed(Button.DPAD_LEFT))  targetRpm -= COARSE_STEP_RPM;
                if (pad.wasJustPressed(Button.X))          targetRpm = Constants.SHOOTER_TARGET_RPM;
                targetRpm = MathUtils.clamp(targetRpm, 0, MAX_RPM);

                // RB 开 / 关，关的时候刹车
                boolean on = spinning.update(pad.wasJustPressed(Controls.START_SHOOTER));
                if (on) {
                    shooter.startShooter(targetRpm);
                } else {
                    shooter.brake();
                }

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
                double ticksPerRpm = Constants.SHOOTER_TICKS_PER_REV / 60.0;
                telemetry.addData("飞轮", on ? "ON 转" : "OFF 刹车");
                telemetry.addData("目标转速", "%.0f RPM", targetRpm);
                telemetry.addData("实际转速", "%.0f RPM", rpm);
                if (on) {
                    telemetry.addData("差值", "%+.0f RPM", rpm - targetRpm);
                    telemetry.addData("状态", shooter.isReady() ? "READY 可以送球" : "还没到速");
                }
                telemetry.addData("ticks/s 目标 / 实际", "%.0f / %.0f",
                        targetRpm * ticksPerRpm, shooter.getEncoderTicksPerSecond());
                telemetry.addData("电池", "%.2f V", batteryVoltage());
                telemetry.addLine();
                telemetry.addLine("RB 开/关  十字键 上/下 ±10  右/左 ±100  X 回到默认");
                telemetry.addLine(intake != null ? "按住 Y 送球，按住 B 吐球" : "（没有进料电机，不能送球）");
                telemetry.addData("调好后填到 Constants.SHOOTER_TARGET_RPM", "%.0f", targetRpm);
                if (!Constants.SHOOTER_USE_VELOCITY) {
                    telemetry.addLine("⚠ 固定功率模式，调转速不起作用");
                }
                loop.addTo(telemetry);
                telemetry.update();
            }
        } finally {
            shooter.stop();
            if (intake != null) {
                intake.stop();
            }
        }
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
