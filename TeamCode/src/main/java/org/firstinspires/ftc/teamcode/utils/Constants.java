package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;

/**
 * FTC Robot Constants — single source of truth for all tuning.
 *
 * <p>Annotated with {@code @Config}, so every {@code public static} field below can also be
 * tuned LIVE from FTC Dashboard (http://192.168.43.1:8080/dash) without re-deploying.
 *
 * <p>★★★ 上机前必调清单 (MUST-TUNE BEFORE DRIVING) ★★★
 * 下面用 [必调] 标出的项目，不改对机器人就跑不正常。完整说明见 ROBOT_GUIDE.md。
 * <ol>
 *   <li>[必调] 驱动电机方向 FL/FR/RL/RR_REVERSED —— 先确认四个轮子都"正功率前进"。</li>
 *   <li>[必调] 里程计 ODO_FORWARD_Y_OFFSET / ODO_STRAFE_X_OFFSET —— 用尺子实测，决定定位精度。</li>
 *   <li>[必调] 里程计 pod 方向 ODO_*_REVERSED + 线数/轮径 ODO_TICKS/DIAMETER。</li>
 *   <li>[必调] IMU 安装方向 IMU_LOGO_DIRECTION / IMU_USB_DIRECTION。</li>
 *   <li>[必调] 设备名 *_NAME —— 必须和 Robot Controller 配置里的名字完全一致。</li>
 *   <li>[调优] 距离/平移/航向 PID、到位容差、死区/曲线、加速度限制。</li>
 * </ol>
 * 每一项在下方都有 [必调]/[调优] 标记。
 */
@Config
public final class Constants {




    // 防止被实例化 (Prevent instantiation)
    private Constants() {}



    // ========== Shooter ==============
    // 所有shooter 需要的参数 详细见subsystem/ShooterSubsystem.java
    public static final int SHOOTER_TICKS_PER_REV = 28; // goBILDA 5201 输出轴
    public static int SHOOTER_TARGET_RPM = 2850; // 默认 2400 ticks/s
    public static final String SHOOTER_NAME = "ShooterMotor"; //NOTE 已完成
    public static final boolean SHOOTER_REVERSED = false;
    public static final boolean SHOOTER_USE_VELOCITY = true;
    public static final double SHOOTER_READY_TOLERANCE_RPM = 50; //Note 如果现在和目标转速的差小于这个数就代表准备完成
    public static final double SHOOTER_POWER = 0.8; //note 用不着 因为Shooter_use_velocity = ture

    // 转速闭环 PIDF（电机控制器里那组）。默认 false = 用 SDK/电机自带的默认值。
    // 用 "Test: Aim + Shooter Tuning" 调好后把四个数填到下面，再把 SHOOTER_USE_CUSTOM_PIDF 改成 true（重新 INIT 生效）。
    // 现在填的是 P=80 I=1 D=27 F=12。F ≈ 32767 / 最高 ticks/s，是最主要的一项。
    public static final boolean SHOOTER_USE_CUSTOM_PIDF = true;
    public static final double SHOOTER_PIDF_P = 80.0;
    public static final double SHOOTER_PIDF_I = 1.0;
    public static final double SHOOTER_PIDF_D = 27.0;
    public static final double SHOOTER_PIDF_F = 12.0;

    // ========== Intake motor2 ==========
    // 详细见 subsystem/IntakeSubsystemForPrimeRobot.java
    public static final double INTAKE_MOTOR2_TICKS_PER_REV = 537.7; // goBILDA 312 RPM（和底盘电机一样）
    public static double INTAKE_MOTOR2_RPM = 30;                    // 目标转速，可在 Dashboard 上实时调

    // ========== Backup Robot Servo (备用机舵机) ==========
    // 详细见 subsystem/BackupServoSubsystem.java。先跑 "Test: Servo" 找到两个位置的数字再填这里，
    // 也可以在 Dashboard 上边看边调。
    public static String BACKUP_SERVO_NAME = "backupServo";   //TODO [必调] 和 Robot Controller 配置里的名字完全一致
    public static double BACKUP_SERVO_REST_POS = 0.4;         //TODO [必调] 收起位：按 START 后先到这里
    public static double BACKUP_SERVO_ACTIVE_POS = 0.6;       //TODO [必调] 展开位：按一下 A 到这里，再按一下回收起位

    // ========== Aiming Subsystem (瞄准/对准子系统) ==========
    public static String AIM_SERVO_NAME = "aimServo";             // [必调] 瞄准舵机设备名（舵机瞄准时它转向对准目标；老的俯仰用法也是这个舵机）
    public static boolean AIM_SERVO_REVERSED = false;            // 舵机方向翻转（上一版实测 true 时目标在右边它却往左转，所以翻成 false）。用 "Test: Aim + Shooter Tuning" 按 LB 边跑边试，对了再填这里
    public static double AIM_SERVO_MIN_POS = 0.0;                // 舵机最小限制位置 (0.0 - 1.0)
    public static double AIM_SERVO_MAX_POS = 1.0;                // 舵机最大限制位置 (0.0 - 1.0)
    public static double AIM_SERVO_DEFAULT_POS = 0.5;            // 开机默认位置（连续旋转舵机请保持等于 AIM_SERVO_STOP_POS，否则开机就转）

    // 瞄准 PID 控制（基于 AprilTag bearing 角度差）
    // 底盘瞄准：输出就是底盘转向功率 [-1, 1]。
    // 舵机瞄准：瞄准舵机是连续旋转舵机，位置是转速不是角度——等于 AIM_SERVO_STOP_POS 不转，
    // 高于它往一边转、低于它往另一边转，离得越远转得越快。输出变成：位置 = 停止位置 ± max(|输出| × AIM_SERVO_SPEED, AIM_SERVO_MIN_OFFSET)。
    // 摄像头必须跟着舵机一起转才是闭环。
    public static double AIM_KP = 0.035;                         // P 增益 (角度度数 -> 输出 [-1, 1])
    public static double AIM_KI = 0.000;                         // I 增益
    public static double AIM_KD = 0.003;                         // D 增益
    public static double AIM_SERVO_SPEED = 0.2;                  // 舵机瞄准：PID 输出为 1.0 时位置离停止位置多远（0.5 是满速），相当于再乘一个增益
    public static double AIM_SERVO_MIN_OFFSET = 0.03;            // 起转偏移：输出不为 0 时位置至少离停止位置这么远（舵机中点附近有死区，太小不转）
    public static double AIM_SERVO_STOP_POS = 0.5;               // 停止位置：舵机不转时发的位置，在 0.5 时还慢慢爬就微调
    public static double AIM_HEADING_TOLERANCE_DEG = 1.5;        // 允许的对准容差(度)
    // 出球口和摄像头不在一个点：对准后标签要在摄像头画面中心线偏一点点，球才会打在标签上（距离越近偏得越多）。
    // 量出来出球口在摄像头左边 7–9 厘米，先填 8。球一直落在目标左边 → 调大；落在右边 → 调小；不想补偿填 0。
    public static double AIM_EXIT_LEFT_OF_CAMERA_CM = 8.0;       // 出球口在摄像头左边多远（厘米），在右边就填负数
    public static double AIM_MANUAL_POWER = 0.5;                 // 正式 TeleOp 里用十字键手动转瞄准舵机时的输出 [0, 1]（和 PID 输出一样，舵机还会乘 AIM_SERVO_SPEED）

    // 目标丢失后继续转：标签从视野边缘跑出去（转过头 / 被挡）时，往它最后出现的那一侧继续慢慢转去找，而不是停住。
    // 标签最后在画面中间附近消失（偏角小于 AIM_LOST_MIN_BEARING_DEG）说明多半是被挡了一下，不转。
    public static boolean AIM_LOST_SEARCH_ENABLED = true;        // 总开关
    public static double AIM_LOST_SEARCH_POWER = 0.3;            // 找目标时的 PID 输出 [0, 1]（舵机瞄准时还会乘 AIM_SERVO_SPEED，所以是慢慢转）
    public static double AIM_LOST_SEARCH_SECONDS = 1.5;          // 最多继续转多久，超时就停（防止转塔一直转下去绕线）
    public static double AIM_LOST_MIN_BEARING_DEG = 10.0;        // 最后一次看到时偏角至少这么大才继续转

    // 里程计预瞄：看不到标签时，按 setPreAimBearingSource 给的方位角去转（见 utils/GoalBearing）。没设来源时不起作用。
    public static double AIM_PREAIM_MAX_POWER = 0.5;             // 预瞄时 PID 输出的上限 [0, 1]
    public static double AIM_PREAIM_TOLERANCE_DEG = 5.0;         // 预瞄偏角小于这个就不再转（剩下的交给摄像头找）
    // 球门（瞄准目标）在里程计坐标系里的位置，单位英寸；原点 = 里程计清零时机器人所在位置，+X 朝前、+Y 朝右。
    // 不想拿卷尺量，就在 "Test: Turret Home + Pre-Aim" 里把标签放进视野按 Y 学习，再把屏幕上的数填回来。
    public static double AIM_GOAL_X = 0.0;                       //TODO [必调]
    public static double AIM_GOAL_Y = 0.0;                       //TODO [必调]

    // ========== Turret (舵机转塔：归零开关 + 角度估算) ==========
    // 角度和输出一律"向左为正"，0 度 = 转塔正对车头前方。详细见 subsystem/TurretTracker.java，
    // 用 "Test: Turret Home + Pre-Aim" 调。
    public static String TURRET_HOME_SWITCH_NAME = "turretHomeSwitch";  //TODO [必调] 和 Robot Controller 配置里的名字完全一致（Digital Device 或 REV Touch Sensor 都行）
    public static boolean TURRET_SWITCH_PRESSED_IS_LOW = true;   // Digital Device：COM→GND、NO→信号时，按下读到 false。REV Touch Sensor 不看这个
    public static int TURRET_HOME_DIRECTION = -1;                //TODO [必调] 往哪边转会碰到开关：+1 向左，-1 向右
    public static double TURRET_HOME_ANGLE_DEG = -90.0;          //TODO [必调] 压着开关时转塔相对车头的角度（度，向左为正）
    public static double TURRET_RANGE_DEG = 180.0;               //TODO [必调] 从开关往另一端最多能转多远（度，用量角器量）
    public static boolean TURRET_SOFT_LIMIT_ENABLED = true;      // 归零后按估算角度限位（保护线缆）
    public static double TURRET_DEG_PER_SEC_PER_OFFSET = 500.0;  //TODO [必调] 舵机位置每偏离停止位置 1.0，转塔每秒转多少度；用 X 键校准
    public static double TURRET_DEADBAND_OFFSET = 0.02;          // 位置偏移小于这个舵机不转（死区），估算角度时当 0
    public static double TURRET_HOMING_POWER = 0.4;              // 归零时的输出 [0, 1]（和 PID 输出一样，舵机还会乘 AIM_SERVO_SPEED）
    public static double TURRET_HOMING_TIMEOUT_SECONDS = 8.0;    // 归零最多转多久
    public static double TURRET_MANUAL_POWER = 0.5;              // 手动转塔（LB / RB）的输出 [0, 1]
    public static double TURRET_CAL_OFFSET = 0.06;               // 校准转速时舵机的位置偏移，尽量接近平时瞄准用的偏移

    // 瞄准篮子口：今年每个篮子口是一组 4 张标签（标签组），组的原点就是篮子口中心，瞄准它就是瞄准篮子。
    // 只选自己联盟的；同时看到好几个就选更高的（高低按"标签组原点比摄像头高多少"量，见 subsystem/BasketSelector.java）。
    public static boolean AIM_AT_BASKET = true;                  // true = 瞄准篮子口；false = 老办法，瞄准下面那张单标签
    public static String AIM_ALLIANCE = "RED";                   //TODO [必调] "RED" 或 "BLUE"：只瞄准自己联盟的，不会选对面的
    public static double AIM_MIN_BASKET_HEIGHT_INCHES = -1000.0; // 篮子口至少要比摄像头高多少英寸才选，更低的永远不选。-1000 = 不限制（只在看到多个时选高的）。
                                                                 // 在 "Test: Aim + Shooter Tuning" 屏幕上能看到每个标签组比摄像头高多少，把这个设在高低两个数之间
    public static double AIM_CAMERA_PITCH_DEG = 0.0;             // 摄像头朝上仰了多少度（向上为正，水平 = 0），用来把高度算准

    // 默认瞄准目标 AprilTag ID（AIM_AT_BASKET = false 时用）
    public static int AIM_TARGET_TAG_ID = 33;

    // 距离 - 自动俯仰角/发射转速拟合系数 (自动根据目标距离 range 计算)
    public static boolean AIM_AUTO_PITCH_ENABLED = true;         // 是否默认开启自动俯仰角调整
    public static double AIM_BASE_RPM = 1000.0;                  // 近距离基础转速
    public static double AIM_RPM_PER_INCH = 15.0;                // 距离每增加1英寸增加的RPM
    public static double AIM_PITCH_BASE_POS = 0.3;               // 近距离基础舵机位置
    public static double AIM_PITCH_PER_INCH = 0.005;             // 距离每增加1英寸增加的舵机位置
    // ========== PID Control ==========
    // [调优] 单编码器距离控制 PID（MoveDistance）
    // 调法: 先只加 KP 到刚开始震荡, 再加 KD 压震荡, 最后视稳态误差加一点 KI。
    public static double DRIVE_KP = 0.8;        // Proportional gain (largerz = faster response)
    public static double DRIVE_KI = 0.0;        // Integral gain (corrects steady-state error)
    public static double DRIVE_KD = 0.1;        // Derivative gain (dampens oscillation)

    // [调优] 位姿控制必须把“英寸”和“角度”分开调，不能共用一套增益。
    // Defaults intentionally preserve the old shared controller behavior; tune each group on-robot.
    public static double TRANSLATION_KP = 0.8;   //TODO MoveToPosition X/Y (inches)
    public static double TRANSLATION_KI = 0.0;
    public static double TRANSLATION_KD = 0.1;
    public static double HEADING_KP = 0.8;       //TODO MoveToPosition heading (degrees)
    public static double HEADING_KI = 0.0;
    public static double HEADING_KD = 0.1;

    // PID计算的输出限制（防止积分饱和）
    // Output limits prevent motor commands from exceeding [-1.0, 1.0]
    public static double PID_MIN_OUTPUT = -1.0; //TODO
    public static double PID_MAX_OUTPUT = 1.0;  //TODO
    public static double PID_MIN_INTEGRAL = -1.0;   //TODO
    public static double PID_MAX_INTEGRAL = 1.0;    //TODO

    // ========== Position Control Tolerances (到位判据) ==========
    // [调优] 自动到位的容差与稳定时间。太松会差很远就算到位，太紧可能永远到不了。
    public static double POSITION_TOLERANCE = 0.5;   //TODO X/Y 到位容差 (inch), 用于 MoveToPosition
    public static double HEADING_TOLERANCE = 2.0;    // 航向到位容差 (deg), 用于 MoveToPosition
    public static double DISTANCE_TOLERANCE = 0.1;   // 直线距离容差 (inch), 用于 MoveDistance
    // 必须在容差内连续保持这么久才算"到位", 防止终点附近来回抖动。
    public static long POSITION_SETTLING_MS = 150;

    public static double PASS_RADIUS = 6.0;

    // ========== Odometry (里程计) ==========
    // [必调] 两个定位轮相对旋转中心的偏移，单位 inch。以下是旧安装位置的估值。
    public static double ODO_FORWARD_Y_OFFSET = -7.1; // 前后轮横向偏移，右为正
    public static double ODO_STRAFE_X_OFFSET = -6.5;  // 横移轮前后偏移，前为正
    public static double ROBOT_RADIUS = 7.1;         // 机器人半径 (inch)

    // [必调] 定位轮插入的 REV Hub 电机编码器口，在 Robot Controller 中的设备名
    public static String ODO_FORWARD_NAME = "odoLeft";
    public static String ODO_STRAFE_NAME = "odoBack";

    // [必调] 前进时 forward 增大，向右平移时 strafe 增大
    public static boolean ODO_FORWARD_REVERSED = false;
    public static boolean ODO_STRAFE_REVERSED = false;

    // 三轮死轮里程计参数，用于机器人位置追踪
    // [必调] 用卷尺实测，单位 inch。错了会直接导致定位/航向漂移。
    public static double TRACK_WIDTH = 14.2;       // 左右平行轮间距 (inch)
    public static double LATERAL_OFFSET = -6.5;    // 横向轮 X 偏移：中心前方为正，后方为负 (inch)

    // [必调] 里程计死轮编码器的设备名 (必须和 Robot Controller 配置里的端口名完全一致)
    public static String ODO_LEFT_NAME = "odoLeft";
    public static String ODO_RIGHT_NAME = "odoRight";
    public static String ODO_BACK_NAME = "odoBack";

    // [必调] 死轮编码器方向；调到"前进时 left/right 增大，向右平移时 back 增大"
    public static boolean ODO_LEFT_REVERSED = false;
    public static boolean ODO_RIGHT_REVERSED = true;
    public static boolean ODO_BACK_REVERSED = false;

    // ========== Encoder (编码器) ==========
    // [校准] 驱动电机编码器参数 (用于 MoveDistance)。按你的电机规格改。
    public static double TICKS_PER_REVOLUTION = 537.7;  //TODO REV HD Hex电机规格
    public static double WHEEL_DIAMETER = 3.77953;      // 驱动轮直径 (inch)

    public static double THREE_POD_TICKS_PER_REVOLUTION = 8192.0; // REV through-bore
    public static double THREE_POD_WHEEL_DIAMETER = 1.37795; // inch (35 mm)

    // goBILDA 4-Bar 默认 32 mm、2000 ticks/rev。48 mm Swingarm 只需修改轮径。
    public static double ODO_TICKS_PER_REVOLUTION = 2000.0;
    public static double ODO_WHEEL_DIAMETER = 32.0 / 25.4; // inch

    // ========== Input Processor (输入处理) ==========
    // [调优] 手柄死区和输入曲线，按驾驶员手感调。
    public static double DEADZONE = 0.08;        //TODO 摇杆死区（低于此值认为0）
    public static double CURVE_POWER = 4.0;      //TODO 输入曲线幂次（>1 低速更细腻）

    // ========== Motor Control (电机控制) ==========
    // 电机功率范围
    public static double MAX_MOTOR_POWER = 1.0;
    public static double MIN_MOTOR_POWER = -1.0;

    // [必调] 驱动电机设备名 (必须和 Robot Controller 配置里的名字完全一致)
    public static String FL_NAME = "FL";    //TODO
    public static String FR_NAME = "FR";    //TODO
    public static String RL_NAME = "RL";    //TODO
    public static String RR_NAME = "RR";    //TODO

    // [必调] 驱动电机方向：跑 MecanumTeleOp 时确认每个轮子"正摇杆=前进"，不对就翻这里。
    public static boolean FL_REVERSED = true; //TODO
    public static boolean FR_REVERSED = false;  //TODO
    public static boolean RL_REVERSED = false;   //TODO
    public static boolean RR_REVERSED = true;  //TODO

    // ========== Movement Timing (移动时序) ==========
    public static long UPDATE_INTERVAL_MS = 10;    // 每个控制周期10毫秒 (参考值)
    // [调优] 每秒允许的最大功率变化量；按真实 dt 计算，不受循环频率影响。
    // 5.0 表示约 0.2 秒从 0 爬到满功率。
    public static double MAX_ACCELERATION = 5.0;
    public static boolean DRIVE_SLEW_ENABLED = true;  // 仅 TeleOp 路径使用；自动 raw drive 不受影响

    // [校准] 横移补偿：麦轮横移通常比前进慢（滚子打滑）。所有横移指令乘这个系数，
    // 让同样大小的指令走出同样的速度——自动斜着走才是直线，场地驾驶的方向也更准。
    // 跑 "Calib: Strafe" 标定（屏幕上直接给建议值）；手动和自动都生效，Pedro 有自己的标定不受影响。
    // 1.0 = 不补偿；常见 1.05 ~ 1.25。
    public static double STRAFE_MULTIPLIER = 1.0;

    // ========== Robot Dimensions (机器人尺寸) ==========
    // 根据实际机器人更新这些值
    public static double ROBOT_LENGTH = 18.0;      //TODO 机器人长度 (inch)
    public static double ROBOT_WIDTH = 16.5;       // 机器人宽度 (inch)

    // ========== Potentiometer (电位器) ==========
    // 线性电位器参数，用于测量物理伸展距离
    public static double POTENTIOMETER_MAX_DISTANCE = 24.0;    //TODO 最大伸展距离 (inch)
    public static double POTENTIOMETER_DEFAULT_OFFSET = 0.0;   // 默认零点偏移 (inch)

    // ========== IMU (惯性测量单元) ==========
    // Control/Expansion Hub 内置 IMU，朝向决定 yaw 的正方向。
    // [必调] 按 Hub 在机器人上的实际安装方向改下面两个字符串，否则场地相对驾驶/航向全错。
    // 取值见 RevHubOrientationOnRobot 枚举: UP/DOWN/LEFT/RIGHT/FORWARD/BACKWARD。
    public static String IMU_NAME = "imu";                 //TODO [必调] 与配置里的 IMU 名一致
    public static String IMU_LOGO_DIRECTION = "UP";       //TODO Hub 上 REV logo 朝向
    public static String IMU_USB_DIRECTION = "FORWARD";   //TODO Hub 上 USB 口朝向

    // ========== Camera (摄像头安装位置) ==========
    // Project frame: X forward, Y right, Z upward. Convert explicitly at vision APIs that use
    // the FTC right-handed (+Y left) frame. Distances are inches; angles are degrees.
    public static double CAMERA_X_OFFSET = 0.0;     //TODO 记得改
    public static double CAMERA_Y_OFFSET = 0.0;
    public static double CAMERA_Z_OFFSET = 0.0;
    public static double CAMERA_YAW = 0.0;
    public static double CAMERA_PITCH = 0.0;
    public static double CAMERA_ROLL = 0.0;
    public static long CAMERA_FRAME_INTERVAL_MS = 0;

    /** Converts drive-motor encoder ticks to inches using live wheel settings. */
    public static double ticksToInches(double ticks) {
        return ticks * Math.PI * WHEEL_DIAMETER / TICKS_PER_REVOLUTION;
    }

    /** Converts odometry dead-wheel encoder ticks to inches using live pod settings. */
    public static double odoTicksToInches(double ticks) {
        return ticks * odoInchesPerTick();
    }

    /** Inches travelled per tick for the three-pod setup. */
    public static double threePodInchesPerTick() {
        return Math.PI * THREE_POD_WHEEL_DIAMETER / THREE_POD_TICKS_PER_REVOLUTION;
    }

    /** Inches travelled per odometry tick for the two-pod setup. */
    public static double odoInchesPerTick() {
        return Math.PI * ODO_WHEEL_DIAMETER / ODO_TICKS_PER_REVOLUTION;
    }
}
