package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;

/** 进料滚轮：只有“转 / 反转 / 停”。motor2 用编码器按 RPM 闭环，编码器线必须接好。 */
public class IntakeSubsystemForPrimeRobot implements Subsystem {
    public static final double MOTOR1_POWER = 1; // intakeMotor1
    private final DcMotor motor1;
    private final DcMotorEx motor2;

    public IntakeSubsystemForPrimeRobot(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(DcMotor.class, "intakeMotor1");
        motor2 = hardwareMap.get(DcMotorEx.class, "intakeMotor2");
        configure(motor1, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        configure(motor2, DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void configure(DcMotor motor, DcMotor.RunMode mode) {
        motor.setPower(0);
        motor.setMode(mode);
    }

    public void intake() {
        intake(true, true);
    }

    /** 两个电机各自决定进不进料，false 的那个停住。 */
    public void intake(boolean motor1On, boolean motor2On) {
        run(motor1On ? 1 : 0, motor2On ? 1 : 0);
    }

    public void outtake() {
        run(-1, -1);
    }

    public void stop() {
        try {
            motor1.setPower(0);
        } finally {
            motor2.setPower(0);
        }
    }

    /** motor2 的实际转速（RPM），打到 telemetry 上核对用。 */
    public double getMotor2Rpm() {
        return motor2.getVelocity() * 60.0 / Constants.INTAKE_MOTOR2_TICKS_PER_REV;
    }

    /** direction：1 进料，-1 吐料，0 停。setVelocity 的单位是每秒 tick 数。 */
    private void run(double direction1, double direction2) {
        motor1.setPower(direction1 * MOTOR1_POWER);
        motor2.setVelocity(direction2 * Constants.INTAKE_MOTOR2_RPM
                * Constants.INTAKE_MOTOR2_TICKS_PER_REV / 60.0);
    }
}
