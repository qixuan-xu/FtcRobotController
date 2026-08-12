# FTC Robot Controller 项目结构图

> 基于当前仓库整理。阅读重点是队伍自研的 `TeamCode`；`FtcRobotController` 主要是 FTC 官方运行框架与示例。
>
> 怎么用机器人 / 怎么调参，看 [`TeamCode/.../ROBOT_GUIDE.md`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ROBOT_GUIDE.md)（主文档）。本文件只讲**代码长什么样、从哪读起**。
>
> 注：本文用 ASCII 画图，任何编辑器都直接显示。（想看渲染版思维导图，可在 Android Studio 启用 Markdown 的 Mermaid 支持，或在 GitHub 上看。）

## 1. 项目全景

```
FTC Robot Controller
├─ TeamCode/  ← 队伍自研，重点看这里
│  ├─ opmode/       入口：驱动站里你点的程序
│  │   ├─ MecanumTeleOp        手动驾驶（机器人坐标系，最简，不用调度器）
│  │   ├─ FieldCentricTeleOp   手动驾驶（场地坐标系，IMU + 命令框架范例）
│  │   ├─ AutoExample          自动示例（命令组 + 里程计 + IMU）
│  │   ├─ MotorDirectionTest   标定：驱动电机方向
│  │   ├─ OdometryTest         标定：死轮方向/几何（+ Dashboard 画位姿）
│  │   └─ ImuTest              标定：IMU 朝向
│  ├─ control/      TeleOpController（输入→四轮功率，含死区/曲线/加速度限制）
│  │                PID（比例/积分/微分，闭环控制）
│  ├─ subsystem/    Subsystem（子系统接口）, DriveSubsystem（底盘）
│  │                ExampleSubsystem（★ 机构模板，赛季揭晓后照它加）
│  ├─ command/      Command, CommandScheduler（多子系统并发 + 按键绑定）
│  │                DefaultDriveCommand（底盘默认：手柄驱动）
│  │                Move（移动命令工厂）
│  │                MoveDistance / MoveSpeedTime / MoveToPosition
│  │                Sequential / Parallel / ParallelRace 命令组
│  │                WaitCommand, InstantCommand
│  ├─ input/        InputProcessor（死区+曲线）, GamepadEx（边沿检测）, Toggle
│  ├─ sensor/       Encoder（编码器）, Odometry（三轮死轮 + 可融合 IMU）
│  │                RobotIMU（Hub 内置 IMU）, Potentiometer（有限行程机构用）
│  ├─ hardware/     DriveHardware（四个驱动电机）
│  │                DriveMath（麦轮解算 + 场地↔机器人坐标旋转）
│  ├─ utils/        Constants（★ 所有可调参数）, DashboardField（画位姿）
│  │                MathUtils, SlewRateLimiter（加速度限制）
│  ├─ pedroPathing/ Pedro 路径跟随（外部库）：Constants, Tuning
│  └─ src/test/     JUnit（坐标、控制、调度器、里程计、Pedro 转换）
│
├─ FtcRobotController/  ← FTC 官方框架与示例（一般不动）
│  ├─ internal/         运行框架（Activity, OpModeRegister, 权限校验…）
│  └─ external/samples/ 官方示例（Basic / Concept / Robot / Sensor / Utility）
│
├─ 构建配置  settings.gradle, build.common.gradle,
│            build.dependencies.gradle, Gradle Wrapper
└─ 文档      ROBOT_GUIDE.md（使用+调参主文档）, doc/（本图）, README
```

## 2. TeamCode 运行关系

**手动 (TeleOp)** — 手柄怎么变成轮子功率：
```
手柄 ─▶ InputProcessor(死区/曲线) ─▶ TeleOpController ─▶ DriveMath(麦轮解算) ─▶ DriveHardware(四电机) ─▶ 底盘
        GamepadEx(边沿检测) ──按键──▶ CommandScheduler ──触发──▶ 命令
        RobotIMU(航向) ─────────────▶ TeleOpController(场地相对驾驶时)
```

**自动 (Auto)** — 命令怎么把机器人开到目标：
```
CommandScheduler ─跑─▶ 命令(MoveToPosition / 命令组) ─▶ DriveSubsystem ─▶ DriveMath ─▶ DriveHardware ─▶ 底盘
   Encoder ×3 ─▶ Odometry ──(位置 x/y/航向)──▶ 命令
   RobotIMU ───(航向融合，更准)──────────────▶ Odometry
   PID ─▶ 命令          Constants ─▶ PID / Odometry / DriveHardware / DriveMath
   ※ 需要平滑曲线路径时，自动那层换成 Pedro Pathing（见 ROBOT_GUIDE §10）
```

关键规则（命令框架）：一个子系统同一时刻只归一条命令；需求不冲突的命令并行跑（开车 + 动机构同时）；抢同一子系统则后者打断前者。

## 3. 推荐阅读顺序

1. [`ROBOT_GUIDE.md`](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ROBOT_GUIDE.md) —— 先读它：整体怎么运作、怎么用、怎么调。
2. `opmode/MecanumTeleOp.java` —— 最简入口，看一次驾驶循环。
3. `input/InputProcessor.java` → `hardware/DriveMath.java` → `hardware/DriveHardware.java` —— 跟踪手柄输入如何变成四个电机功率。
4. `subsystem/DriveSubsystem.java` + `command/Command.java` → `command/CommandScheduler.java` —— 理解子系统 / 命令 / 并发调度。
5. `sensor/Encoder.java` → `sensor/Odometry.java` → `sensor/RobotIMU.java` + `control/PID.java` —— 理解闭环定位与航向。
6. `command/MoveToPositionCommand.java` —— 综合应用（里程计 + PID + 坐标旋转 + 到位判据）。
7. `utils/Constants.java` —— 查看所有可调机器人参数。
8. `TeamCode/src/test/java` —— 用 Gradle/JUnit 自动验证坐标、调度器和控制行为。
9. （进阶）`pedroPathing/` + ROBOT_GUIDE §10 —— 路径跟随。

## 4. 目录职责速查

| 路径 | 职责 |
| --- | --- |
| `TeamCode/.../opmode/` | 所有可运行程序入口（驾驶 / 自动 / 标定） |
| `TeamCode/.../subsystem/` + `command/` | 子系统 + 命令框架（自动和复杂动作） |
| `TeamCode/.../sensor/` + `control/` + `hardware/` | 传感器、控制算法、底盘硬件 |
| `TeamCode/.../utils/Constants.java` | 所有可调参数（一个文件） |
| `TeamCode/.../pedroPathing/` | Pedro 路径跟随（外部库，需 Gradle sync） |
| `TeamCode/src/test/java/` | Gradle/JUnit 自动测试；原有纯逻辑测试也由它调用 |
| `FtcRobotController/internal/` | FTC 应用入口与内部集成 |
| `FtcRobotController/external/samples/` | 官方 OpMode 与硬件示例库 |
| `gradle/`、`*.gradle` | Android / FTC SDK 构建和依赖配置 |
| `doc/` | 项目图片、法律文件与本结构图 |
| `libs/` | 本地库及调试签名文件 |
