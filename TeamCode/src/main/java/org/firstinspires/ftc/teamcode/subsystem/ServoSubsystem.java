package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * 备用机舵机：按一下在「收起位」和「展开位」之间切换。
 *
 * <p>两个位置的数字先用 "Test: Servo" 测出来，再填到 {@code Constants} 的 Backup Robot Servo 一节；
 * 也可以在 FTC Dashboard 上边看边改，{@link #periodic()} 每圈都会重新发一次，改了立刻生效。
 *
 * <p>配置里没有这个舵机时不会报错崩掉，只是所有操作都变成空操作（{@link #isConnected()} 为 false），
 * 底盘照样能开。
 */
public class ServoSubsystem implements Subsystem {
    private final Servo servo;   // 配置里没有时为 null
    private boolean active;      // false = 收起位，true = 展开位
    private boolean enabled;     // 第一次 rest()/toggle() 之前不发指令，INIT 阶段舵机不动

    public ServoSubsystem(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, Constants.BACKUP_SERVO_NAME);
    }

    public boolean isConnected() {
        return servo != null;
    }

    /** 回到收起位。按 START 后调一次。 */
    public void rest() {
        active = false;
        enabled = true;
        periodic();
    }

    /** 收起 ↔ 展开 切换。 */
    public void toggle() {
        active = !active;
        enabled = true;
        periodic();
    }

    public boolean isActive() {
        return active;
    }

    public double getTargetPosition() {
        double target = active ? Constants.BACKUP_SERVO_ACTIVE_POS : Constants.BACKUP_SERVO_REST_POS;
        return MathUtils.clamp(target, 0.0, 1.0);
    }

    @Override
    public void periodic() {
        if (servo != null && enabled) {
            servo.setPosition(getTargetPosition());
        }
    }
}
