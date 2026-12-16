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
    public static boolean AIM_SERVO_REVERSED = false;           // 舵机方向翻转。实测 true 时自动瞄准往反方向转（目标在右边它往左），所以是 false。
                                                                 // 代码约定输出正 = 向左；手动摇杆方向在各 OpMode 里自己换算，别为了摇杆手感改这里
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
    // 摄像头和出球方向不平行（支架歪了）：出球口对准篮子时，篮子不在画面中间，而是固定偏一个角度。
    // 量法：开 "Test: Aim + Shooter Tuning"，右摇杆手动把出球口对准篮子，把"实测摄像头偏航"那行的数填进来。
    public static double AIM_CAMERA_YAW_DEG = 0.0;               //TODO [必调] 摄像头比出球方向往左偏多少度（往右偏填负数）
    public static double AIM_MANUAL_POWER = 0.5;                 // 正式 TeleOp 里用十字键手动转瞄准舵机时的输出 [0, 1]（和 PID 输出一样，舵机还会乘 AIM_SERVO_SPEED）

    // 摄像头延迟补偿：从拍下画面到读到 AprilTag 结果有 CAMERA_LATENCY_MS 的延迟，这段时间里转塔 / 底盘还在转。
    // 打开后 bearing 会减掉"拍照到现在摄像头又转了多少"（见 subsystem/CameraLatencyCompensator）。
    // 转塔转了多少按 发给舵机的位置偏移 × TURRET_DEG_PER_SEC_PER_OFFSET 估算，所以那个数要先校准准；
    // 底盘转了多少要 OpMode 调 setChassisHeadingSource 给航向，没给就只补转塔。
    public static boolean AIM_LATENCY_COMP_ENABLED = true;       // 总开关；怀疑补偿有问题时关掉对比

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
    // 微动开关装在行程正中间：压到开关时转塔正对车头（0°），从那里往右最多 270°、往左最多 180°。
    public static int TURRET_HOME_DIRECTION = -1;                // 归零时先往哪边找开关：+1 向左，-1 向右（这边找不到会自动掉头）
    public static double TURRET_HOME_ANGLE_DEG = 0.0;            // 压着开关时转塔相对车头的角度（度，向左为正）；开关在正中间 = 0
    public static double TURRET_LEFT_RANGE_DEG = 180.0;          // 从开关往左最多能转多少度
    public static double TURRET_RIGHT_RANGE_DEG = 270.0;         // 从开关往右最多能转多少度
    public static boolean TURRET_SOFT_LIMIT_ENABLED = true;      // 归零后按估算角度限位（保护线缆）
    public static double TURRET_DEG_PER_SEC_PER_OFFSET = 500.0;  // 没有转速表时用：舵机位置每偏离停止位置 1.0，转塔每秒转多少度；用 X 键校准
    // 转速表：拔掉转塔的线，跑 "Test: Turret Speed Table" 实测每档偏移的转速（左右分开），存在 /sdcard/FIRST/turret_speed_table.csv，
    // 程序启动时自动读。比上面一个系数准得多（舵机有死区、会饱和、左右不一样快）。没有文件就还用上面的系数。
    public static boolean TURRET_USE_SPEED_TABLE = true;
    // 机器人上没有转速表文件时用这张（2026-12-15 Axon MAX + 5:1 实测，线拔掉测的）。格式：偏移,向左度每秒,向右度每秒，每档用 ; 隔开。
    // 重测后文件会自动更新、优先用文件；想让换了 Control Hub 也能用新表，就把新数抄到这里。
    public static String TURRET_SPEED_TABLE_DEFAULT =
            "0.03,8.48,5.31; 0.04,18.73,17.81; 0.05,26.89,26.32; 0.06,36.14,34.59; 0.08,52.44,51.41; "
            + "0.10,69.93,67.89; 0.12,86.71,85.73; 0.15,115.00,114.28; 0.20,147.98,150.29; "
            + "0.30,154.43,155.78; 0.50,153.89,155.94";
    public static double TURRET_DEADBAND_OFFSET = 0.02;          // 位置偏移小于这个舵机不转（死区），估算角度时当 0
    public static double TURRET_HOMING_POWER = 0.5;              // 归零快找时的输出 [0, 1]（和 PID 输出一样，舵机还会乘 AIM_SERVO_SPEED）
    public static double TURRET_HOMING_SLOW_POWER = 0.15;        // 冲过开关后慢慢回去的输出 [0, 1]；太小舵机不转时会按 AIM_SERVO_MIN_OFFSET 起转
    public static double TURRET_HOMING_SETTLE_SECONDS = 0.3;     // 碰到开关后先停多久再看开关（等转塔停稳）
    public static double TURRET_HOMING_SLOW_TIMEOUT_SECONDS = 4.0; // 慢回最多转多久，还没碰到开关算失败
    public static double TURRET_HOMING_TIMEOUT_SECONDS = 8.0;    // 归零第一个方向最多转多久，没找到就掉头再转最多 2 倍；要够从一端走回开关
    // 绕行：行程 450° 比一圈长，目标在限位外时自动瞄准会绕另一边转过去（比如在 +175° 时目标跑到 +185°，就往右转到 -175°）。
    public static boolean TURRET_UNWIND_ENABLED = true;          // 总开关
    public static double TURRET_UNWIND_OFFSET = 0.5;             // 绕行时舵机位置离停止位置多远（不乘 AIM_SERVO_SPEED）：0.5 = 位置 1.0 / 0.0，满速
    public static double TURRET_UNWIND_SLOWDOWN_DEG = 60.0;      // 绕到离目标还剩这么多度时开始减速，降到 AIM_SERVO_SPEED（平时瞄准的最快速度），免得冲过头
    public static double TURRET_UNWIND_MARGIN_DEG = 5.0;         // 目标只超出限位这么多度以内就不绕，停在限位上等（防止边界附近来回绕）
    public static double TURRET_UNWIND_ARRIVE_DEG = 10.0;        // 绕到离目标这么多度以内就交回 PID
    public static double TURRET_MANUAL_POWER = 0.5;              // 手动转塔（LB / RB）的输出 [0, 1]
    public static double TURRET_CAL_OFFSET = 0.06;               // 校准转速时舵机的位置偏移，尽量接近平时瞄准用的偏移

    // 瞄准篮子口：今年每个篮子口是一组 4 张标签（标签组），组的原点就是篮子口中心，瞄准它就是瞄准篮子。
    // 只选自己联盟的；同时看到好几个就选更高的（高低按"标签组原点比摄像头高多少"量，见 subsystem/BasketSelector.java）。
    public static boolean AIM_AT_BASKET = true;                  // true = 瞄准篮子口；false = 老办法，瞄准下面那张单标签
    public static String AIM_ALLIANCE = "RED";                   //TODO [必调] "RED" 或 "BLUE"：只瞄准自己联盟的，不会选对面的
    public static double AIM_MIN_BASKET_HEIGHT_INCHES = -1000.0; // 篮子口至少要比摄像头高多少英寸才选，更低的永远不选。-1000 = 不限制（只在看到多个时选高的）。
                                                                 // 在 "Test: Aim + Shooter Tuning" 屏幕上能看到每个标签组比摄像头高多少，把这个设在高低两个数之间
    public static double AIM_CAMERA_PITCH_DEG = 45.0;            // 摄像头朝上仰了多少度（向上为正，水平 = 0），用来把高度算准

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

    // [必调] 定位轮插入的 REV Hub 电机编码器口，在 Robot Controller 中的设备名。
    // 编码器口和旁边的电机口在配置里是同一个设备、同一个名字：现在竖轮插 Control Hub 编码器口 0（电机口 0 是 FL），
    // 横轮插编码器口 1（电机口 1 是 RL），所以名字就是 FL / RL。见 res/xml/robot_template.xml。
    // 共用口的电机设了反向（FL_REVERSED 等）不影响这里：读数时会把电机方向抵消掉，只看 ODO_*_REVERSED。
    public static String ODO_FORWARD_NAME = "FL";
    public static String ODO_STRAFE_NAME = "RL";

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
    public static double CAMERA_LATENCY_MS = 45.0;  // 拍下画面 → AprilTag 结果可读 的总延迟（毫秒，实测 45）

    // 防拖影：自动曝光在室内会拉到 30ms+，转塔一转画面就糊。改成手动短曝光，再用增益把亮度补回来。
    // 可在 Dashboard 实时调，改完下一帧就生效。调法：曝光往小调到标签刚好还能稳定识别，暗了就加增益。
    public static boolean CAMERA_MANUAL_EXPOSURE = true;  // false = 交回摄像头自动曝光
    public static int CAMERA_EXPOSURE_MS = 6;              //TODO [调优] 曝光时间（毫秒），越小越不糊、越暗
    public static int CAMERA_GAIN = 100;                   //TODO [调优] 增益，越大越亮、噪点越多（OV9281 范围 0–100，超出会自动夹住）
    // 分辨率：SDK 默认 640x480（4:3），很多宽角摄像头在 4:3 下会把画面两边裁掉。换成 16:9（比如 1280x720、800x448）能看到更宽。
    // 摄像头支持哪些分辨率，开 "AprilTag Test" 看 "支持的分辨率" 那行。填了不支持的会自动退回 640x480，不会崩。
    // 只在 OpMode 启动时读一次。分辨率越高越慢，720p 建议配 MJPEG。
    public static int CAMERA_WIDTH = 1280;                 // 1280x800 = 传感器全幅（720 会裁上下）；0 = 用默认 640x480
    public static int CAMERA_HEIGHT = 800;
    public static boolean CAMERA_MJPEG = true;             // true = MJPEG 传输（高分辨率下帧率高很多），false = YUY2
    public static double CAMERA_APRILTAG_DECIMATION = 3;   // AprilTag 先把图缩小几倍再找标签：越大越快，但远处小标签越难认出。720p 建议 3，640x480 用 2
    public static double CAMERA_DASHBOARD_FPS = 10;        // 把摄像头画面推到 FTC Dashboard 的帧率（只是给人看，不影响识别）；0 = 不推，省 CPU 和 WiFi
    public static int CAMERA_DASHBOARD_WIDTH = 640;        // 推给 Dashboard 的画面缩到多宽（像素）。原图 1280 宽太大：Control Hub 压缩慢、识别会掉帧；0 = 不缩

    // 镜头标定（单位：像素）。不填 SDK 只能猜焦距，AprilTag 的距离 / 角度会偏。
    // 怎么标：开 "Calib: Camera Capture" 拍棋盘格，电脑上跑 tools/camera-calibration/calibrate_camera.py，把它输出的几行贴过来。
    // 标定在哪个分辨率下做的就填哪个；以后换成同宽高比的分辨率会自动缩放，宽高比不同就不用。
    public static double CAMERA_FX = 682.23;               // 2026-12-16 标定（40 张，RMS 0.85px）；0 = 没标定
    public static double CAMERA_FY = 683.44;
    public static double CAMERA_CX = 629.18;
    public static double CAMERA_CY = 378.38;
    // 镜头畸变（OpenCV k1 k2 p1 p2 k3，标定脚本一起算出来）。SDK 不管畸变，广角镜头画面边缘的偏角会被低估、距离偏远；
    // 打开 CAMERA_UNDISTORT 就在 AprilTagVision 里按这些系数把每个结果的方向和远近改回来。
    public static boolean CAMERA_UNDISTORT = true;
    public static double CAMERA_K1 = -0.337401;
    public static double CAMERA_K2 = 0.116138;
    public static double CAMERA_P1 = -0.001291;
    public static double CAMERA_P2 = 0.004512;
    public static double CAMERA_K3 = -0.017316;
    public static int CAMERA_CALIB_WIDTH = 1280;
    public static int CAMERA_CALIB_HEIGHT = 800;
    public static int CALIB_BOARD_COLS = 9;                // 棋盘格横向内角点数（= 格子数 - 1），和打印的棋盘一致
    public static int CALIB_BOARD_ROWS = 6;                // 纵向内角点数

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
