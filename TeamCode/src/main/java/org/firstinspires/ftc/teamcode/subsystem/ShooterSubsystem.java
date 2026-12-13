package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;

/**
 * 发射飞轮。
 *
 * <p>默认用电机自带的<b>转速闭环</b>（{@code setVelocity}）：电池电压掉下去也能保持同样的转速，
 * 每一发才打得一样远。这需要接上电机的编码器线；没接的话把
 * {@code Constants.SHOOTER_USE_VELOCITY} 改成 false，改用固定功率（重新 INIT 生效）。
 *
 * <p>所有可调数字都在 {@code Constants} 的 Shooter 一节，可以在 FTC Dashboard 上边转边调转速。
 */
public class ShooterSubsystem implements Subsystem {
    private final DcMotorEx motor;
    private final boolean velocityMode;
    private boolean running;
    private double targetRpm = Constants.SHOOTER_TARGET_RPM;
    private DcMotor.ZeroPowerBehavior zeroPowerBehavior;
    private boolean handTurning;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, Constants.SHOOTER_NAME);
        motor.setDirection(Constants.SHOOTER_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        // 默认 stop() 滑停（飞轮很重，急刹对齿轮冲击大）；要刹车就调 brake()。
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        velocityMode = Constants.SHOOTER_USE_VELOCITY;
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(velocityMode
                ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        if (velocityMode && Constants.SHOOTER_USE_CUSTOM_PIDF) {
            setVelocityPIDF(Constants.SHOOTER_PIDF_P, Constants.SHOOTER_PIDF_I,
                    Constants.SHOOTER_PIDF_D, Constants.SHOOTER_PIDF_F);
        }
        motor.setPower(0);
    }

    /** 电机控制器里转速闭环当前用的 PIDF（没打开自定义时就是电机自带的默认值）。 */
    public PIDFCoefficients getVelocityPIDF() {
        return motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /** 改转速闭环的 PIDF，转着的时候改也马上生效。固定功率模式下没用。 */
    public void setVelocityPIDF(double p, double i, double d, double f) {
        motor.setVelocityPIDFCoefficients(p, i, d, f);
    }

    /** 开始转。按住期间每圈都调也没关系，还能让 Dashboard 上改的转速立刻生效。 */
    public void startShooter() {
        startShooter(Constants.SHOOTER_TARGET_RPM);
    }

    /** 按指定转速转（测试转速时用）。固定功率模式下 rpm 不起作用，仍用 SHOOTER_POWER。 */
    public void startShooter(double rpm) {
        running = true;
        targetRpm = rpm;
        if (handTurning) {
            handTurning = false;
            if (velocityMode) {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
        if (velocityMode) {
            motor.setVelocity(rpm * Constants.SHOOTER_TICKS_PER_REV / 60.0);
        } else {
            motor.setPower(Constants.SHOOTER_POWER);
        }
    }

    /** 停下并滑停（FLOAT）：飞轮自己慢慢停。 */
    public void stop() {
        running = false;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
    }

    /** 停下并刹车（BRAKE）：电机短接，飞轮很快停住、停稳不乱转。每圈都调也没关系。 */
    public void brake() {
        running = false;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    /**
     * 关掉转速闭环、松开电机（FLOAT），飞轮可以用手自由转，编码器照样计数（量 ticks/圈 用）。
     * 下次 startShooter 会自动恢复转速闭环。
     */
    public void releaseForHandTurning() {
        running = false;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        handTurning = true;
        motor.setPower(0);
    }

    /** 编码器累计计数（ticks），开机时清零。 */
    public int getEncoderPosition() {
        return motor.getCurrentPosition();
    }

    /** 只在真的变了才写硬件，免得每圈多发一条命令拖慢循环。 */
    private void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (behavior != zeroPowerBehavior) {
            motor.setZeroPowerBehavior(behavior);
            zeroPowerBehavior = behavior;
        }
    }

    public boolean isRunning() {
        return running;
    }

    /** 最近一次 startShooter 用的目标转速（RPM）。 */
    public double getTargetRpm() {
        return targetRpm;
    }

    /** 当前转速（RPM）。没接编码器时恒为 0。 */
    public double getRpm() {
        return getEncoderTicksPerSecond() * 60.0 / Constants.SHOOTER_TICKS_PER_REV;
    }

    public double getEncoderTicksPerSecond() {
        return motor.getVelocity();
    }

    /**
     * 转速到了没有：到了再送球，每一发才打得一样远。
     * 固定功率模式量不到转速，只要在转就算准备好（自己掌握加速时间）。
     */
    public boolean isReady() {
        if (!running) {
            return false;
        }
        if (!velocityMode) {
            return true;
        }
        return Math.abs(getRpm() - targetRpm) <= Constants.SHOOTER_READY_TOLERANCE_RPM;
    }
}