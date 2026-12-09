package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** 进料滚轮：只有“转 / 反转 / 停”。motor2 用编码器闭环稳速，编码器线必须接好。 */
public class IntakeSubsystemForPrimeRobot implements Subsystem {
    public static final double MOTOR1_POWER = 1; // intakeMotor1
    public static final double MOTOR2_POWER = 0.1; // intakeMotor2，编码器闭环：最高转速的比例
    private final DcMotor motor1;
    private final DcMotor motor2;

    public IntakeSubsystemForPrimeRobot(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(DcMotor.class, "intakeMotor1");
        motor2 = hardwareMap.get(DcMotor.class, "intakeMotor2");
        configure(motor1, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        configure(motor2, DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void configure(DcMotor motor, DcMotor.RunMode mode) {
        motor.setPower(0);
        motor.setMode(mode);
    }

    public void intake() {
        setPower(MOTOR1_POWER, MOTOR2_POWER);
    }

    public void outtake() {
        setPower(-MOTOR1_POWER, -MOTOR2_POWER);
    }

    public void stop() {
        try {
            motor1.setPower(0);
        } finally {
            motor2.setPower(0);
        }
    }

    private void setPower(double power1, double power2) {
        motor1.setPower(power1);
        motor2.setPower(power2);
    }
}
