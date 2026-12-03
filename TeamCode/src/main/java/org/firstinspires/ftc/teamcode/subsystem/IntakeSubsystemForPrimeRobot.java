package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** 进料滚轮：只有“转 / 反转 / 停”，不需要位置传感器和 PID。 */
public class IntakeSubsystemForPrimeRobot implements Subsystem {
    public static final double INTAKE_POWER = 0.3;
    private final DcMotor motor1;
    private final DcMotor motor2;

    public IntakeSubsystemForPrimeRobot(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(DcMotor.class, "intakeMotor1");
        motor2 = hardwareMap.get(DcMotor.class, "intakeMotor2");
        configure(motor1);
        configure(motor2);
    }

    private void configure(DcMotor motor) {
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void intake() {
        setPower(INTAKE_POWER);
    }

    public void outtake() {
        setPower(-INTAKE_POWER);
    }

    public void stop() {
        try {
            motor1.setPower(0);
        } finally {
            motor2.setPower(0);
        }
    }

    private void setPower(double power) {
        motor1.setPower(power);
        motor2.setPower(power);
    }
}
