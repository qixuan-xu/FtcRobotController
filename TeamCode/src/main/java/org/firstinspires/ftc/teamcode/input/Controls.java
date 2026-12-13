package org.firstinspires.ftc.teamcode.input;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.input.GamepadEx.Button;

/** ★ 全队键位表：改键只改这个文件 ★ */
public final class Controls {

    // ===== 驾驶员（gamepad1）=====
    public static Button INTAKE_IN     = Button.Y;        // 按住吸
    public static Button INTAKE_OUT    = Button.B;        // 按住吐
    public static Button INTAKE1_TOGGLE = Button.Y;       // 主机器人：按一下开/关 intakeMotor1
    public static Button INTAKE2_RUN    = Button.X;       // 主机器人：按住转 intakeMotor2，松开停
    public static Button SLOW_MODE     = Button.LEFT_BUMPER;   // 按一下切换慢速档
    public static Button RESET_HEADING = Button.OPTIONS;
    public static Button START_SHOOTER = Button.RIGHT_BUMPER;  // 主机器人：按一下开/关；备用机器人：按住转
    public static Button SERVO_TOGGLE  = Button.A;        // 按一下切换（备用机舵机 收起/展开）

    // ===== 操作手（gamepad2）=====
    public static Button ARM_UP      = Button.DPAD_UP;    // 按住抬
    public static Button ARM_DOWN    = Button.DPAD_DOWN;  // 按住放
    public static Button CLAW_TOGGLE = Button.X;          // 按一下开 / 关

    // 瞄准（主机器人，gamepad1）：按住左扳机自动对准；不按的时候十字键左右手动把舵机往左 / 往右转。
    // 右摇杆要用来转底盘，所以手动转不用摇杆。INIT 阶段（按 ▶ 之前）十字键左 / 右用来选红队 / 蓝队。
    public static double AIM_TRIGGER_THRESHOLD = 0.3;     // 左扳机超过这个值算"按住"
    public static Button AIM_TURN_LEFT  = Button.DPAD_LEFT;
    public static Button AIM_TURN_RIGHT = Button.DPAD_RIGHT;
    public static Button ALLIANCE_RED   = Button.DPAD_LEFT;   // 只在 INIT 阶段有用
    public static Button ALLIANCE_BLUE  = Button.DPAD_RIGHT;  // 只在 INIT 阶段有用

    public static double SLOW_SCALE = 0.66;               // 慢速档约 40% 功率

    // ===== 下面一般不用改 =====
    private final GamepadEx driver;
    private final GamepadEx operator;
    private boolean slow;

    public Controls(Gamepad gamepad1, Gamepad gamepad2) {
        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
    }

    /** 每圈循环开头调用一次，而且只调一次。 */
    public void update() {
        driver.readButtons();
        operator.readButtons();
        if (driver.wasJustPressed(SLOW_MODE)) slow = !slow;
    }

    // 底盘
    private double scale()  { return slow ? SLOW_SCALE : 1.0; }
    public double forward() { return -driver.leftStickY() * scale(); }   // 摇杆上推是负数
    public double strafe()  { return driver.leftStickX() * scale(); }
    public double turn()    { return -driver.rightStickX() * scale(); }  // 逆时针为正
    public boolean resetHeading() { return driver.wasJustPressed(RESET_HEADING); }

    // 进料：按住
    public boolean intakeIn()  { return driver.isDown(INTAKE_IN); }
    public boolean intakeOut() { return driver.isDown(INTAKE_OUT); }

    // 主机器人进料：电机 1 按一下切换，电机 2 按住才转
    public boolean intake1Toggle() { return driver.wasJustPressed(INTAKE1_TOGGLE); }
    public boolean intake2Run()    { return driver.isDown(INTAKE2_RUN); }

    // 手臂：按住
    public boolean armUp()   { return operator.isDown(ARM_UP); }
    public boolean armDown() { return operator.isDown(ARM_DOWN); }

    //NOTE Shooter
    public boolean shooter() { return driver.isDown(START_SHOOTER); }              // 按住
    public boolean shooterToggle() { return driver.wasJustPressed(START_SHOOTER); } // 按一下切换

    // 瞄准：按住左扳机自动对准
    public boolean aimHeld() { return driver.raw().left_trigger > AIM_TRIGGER_THRESHOLD; }
    /** 手动转瞄准舵机：往左 +1，往右 -1，都不按 0（和 PID 输出一样，正 = 向左）。 */
    public int aimManualTurn() {
        return (driver.isDown(AIM_TURN_LEFT) ? 1 : 0) - (driver.isDown(AIM_TURN_RIGHT) ? 1 : 0);
    }
    public boolean allianceRed()  { return driver.wasJustPressed(ALLIANCE_RED); }
    public boolean allianceBlue() { return driver.wasJustPressed(ALLIANCE_BLUE); }

    // 备用机舵机：按一下切换
    public boolean servoToggle() { return driver.wasJustPressed(SERVO_TOGGLE); }

    // 爪子：按一下切换
    public boolean clawToggle() { return operator.wasJustPressed(CLAW_TOGGLE); }
}