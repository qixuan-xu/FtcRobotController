# FTC Robot Controller 项目思维导图

> 基于当前仓库整理。阅读重点是队伍自研的 `TeamCode`；`FtcRobotController` 主要是 FTC 官方运行框架与示例。

## 1. 项目全景

```mermaid
mindmap
  root((FTC Robot Controller))
    TeamCode
      control 控制层
        TeleOpController
          处理前进、横移、转向输入
          计算并下发麦克纳姆轮功率
        PID
          比例、积分、微分控制
          输出与积分限幅
      Command 指令层
        Command
          initialize
          execute
          isFinished
          end
        CommandScheduler
          单指令顺序调度
          取消与中断处理
          适配 OpMode 循环
        Move 指令工厂
          MoveDistanceCommand
          MoveSpeedTimeCommand
          MoveToPositionCommand
      hardware 硬件层
        DriveHardware
          HardwareMap 绑定四个电机
          功率、方向与运行模式
        DriveMath
          麦克纳姆轮运动学
      input 输入层
        InputProcessor
          死区处理
          输入曲线
      sensor 传感层
        Potentiometer
          归一化位置
          距离与零点校准
        Odometry
          三轮里程计
          X、Y、航向估算
      utils 工具层
        Constants
          PID 参数
          底盘与里程计参数
          电机配置
        MathUtils
          限幅与归一化
          角度和距离计算
      test 测试与模拟
        LogicTests
          输入、方向、PID、调度器测试
        Main 与 RobotSimPanel
          键盘驾驶模拟
          轮速可视化
      Android 资源
        AndroidManifest.xml
        res values、raw、xml
    FtcRobotController
      internal 运行框架
        FtcRobotControllerActivity
        FtcOpModeRegister
        PermissionValidatorWrapper
      external samples 官方示例
        Basic 基础结构
        Concept 功能概念
        Robot 驾驶与导航
        Sensor 传感器
        Utility 实用工具
      Android 资源
        控制器界面布局
        菜单与应用设置
        图标、声音与样式
    构建与配置
      settings.gradle
        FtcRobotController 模块
        TeamCode 模块
      根 build.gradle
      build.common.gradle
      build.dependencies.gradle
      gradle.properties
      Gradle Wrapper
    文档与依赖
      README.md
      doc
        media
        legal
      libs
        FTC 调试签名
```

## 2. TeamCode 运行关系

```mermaid
flowchart LR
    Gamepad[手柄输入] --> Input[InputProcessor<br/>死区与曲线]
    Input --> Controller[TeleOpController]
    Controller --> DriveMath[DriveMath<br/>麦克纳姆轮解算]
    DriveMath --> Hardware[DriveHardware<br/>四电机功率]
    Hardware --> Motors[机器人底盘]

    Scheduler[CommandScheduler] --> Command[Command 生命周期]
    Command --> Move[距离 / 定时 / 定位指令]
    Move --> Controller

    Pot[Potentiometer] --> Move
    Pot --> Odom[Odometry]
    Odom --> Move
    PID[PID] --> Move
    Constants[Constants] --> PID
    Constants --> Odom
    Constants --> Hardware
    Math[MathUtils] --> Input
    Math --> DriveMath
    Math --> Move
```

## 3. 推荐阅读顺序

1. `TeamCode/control/TeleOpController.java`：了解驾驶控制总入口。
2. `TeamCode/input/InputProcessor.java` → `hardware/DriveMath.java` → `hardware/DriveHardware.java`：跟踪手柄输入如何变成四个电机的功率。
3. `TeamCode/Command/Command.java` → `CommandScheduler.java` → 三个具体移动指令：理解非阻塞动作调度。
4. `TeamCode/sensor/Potentiometer.java` → `Odometry.java` → `control/PID.java`：理解闭环定位与距离控制。
5. `TeamCode/utils/Constants.java`：查看所有可调机器人参数。
6. `TeamCode/test/LogicTests.java` 与 `test/Main.java`：通过逻辑测试和桌面模拟验证行为。

## 4. 目录职责速查

| 路径 | 职责 |
| --- | --- |
| `TeamCode/` | 队伍实际开发、测试和调参区域 |
| `FtcRobotController/internal/` | FTC Robot Controller 应用入口与内部集成 |
| `FtcRobotController/external/samples/` | 官方 OpMode 与硬件示例库 |
| `gradle/`、`*.gradle` | Android/FTC SDK 构建和依赖配置 |
| `doc/` | 项目图片、法律文件与本思维导图 |
| `libs/` | 本地库及调试签名文件 |
