# 机器人程序指南 (ROBOT_GUIDE)

我们队 FTC 程序的使用手册：开车、标定、写自动、调参。**代码是唯一标准**，手册和代码对不上时以代码为准，并顺手改手册。

### 目录
0. [这份手册怎么读](#0-这份手册怎么读)
1. [30 秒看懂程序怎么跑](#1-30-秒看懂程序怎么跑)
2. [快速上手：先把车开起来](#2-快速上手先把车开起来)
3. [第一次上机：标定六步](#3-第一次上机标定六步)
4. [写自动](#4-写自动)：[选写法](#41-先选写法) · [路线编辑器](#42-路线编辑器推荐) · [Java 命令组](#43-用-java-写命令组) · [走到点是怎么走的](#44-走到点是怎么走的)
5. [手动驾驶和按键](#5-手动驾驶和按键)
6. [新赛季加机构](#6-新赛季加机构)
7. [调参参考：Constants 一览](#7-调参参考constants-一览)
8. [调试工具：FTC Dashboard 和 telemetry](#8-调试工具ftc-dashboard-和-telemetry)
9. [Pedro Pathing（进阶，可选）](#9-pedro-pathing进阶可选)
10. [开发环境、版本与测试](#10-开发环境版本与测试)
11. [常见问题](#11-常见问题)
12. [附录：项目结构和词汇表](#12-附录项目结构和词汇表)

---

## 0. 这份手册怎么读

| 我要…… | 读这些 |
|---|---|
| 先把车开起来 | 2 |
| 新车 / 换了硬件 | 2 → 3 |
| 写自动 | 4 |
| 改手动、加按键 / 加机构 | 1 → 5 / 6 |
| 查参数 / 出问题 / 查词 | 7 / 11 / 12 |

**三条总原则**

1. **可调数字都在 [`utils/Constants.java`](utils/Constants.java)**（下文简称 `Constants`）。Pedro 有一个同名的 [`pedroPathing/Constants.java`](pedroPathing/Constants.java)，import 时看清包名。
2. **坐标约定**：+X = 前，+Y = **右**，角度**逆时针为正**，单位英寸和度。所以朝向 90° 是车头朝**左**，−90° 才朝右。Pedro 例外，它的 +Y 朝左（见 9）。
3. **在 FTC Dashboard 上改的值只在内存里**：重启 App、断电、重新部署都会变回 `Constants.java` 里的值。**调好一定抄回 `Constants.java`。**

---

## 1. 30 秒看懂程序怎么跑

- **OpMode**：驱动站上能点的一个程序（`@TeleOp` 手动 / `@Autonomous` 自动）。
- **子系统 (Subsystem)**：一个机构，比如底盘、手臂。里程计也是子系统，但只被读取。
- **命令 (Command)**：一件要做的事（走到某点、抬臂、等 0.3 秒），用 `getRequirements()` 声明要用哪些子系统。
- **调度器 (CommandScheduler)**：每圈安排所有命令，保证一个子系统同一时间只归一条命令。

```
OpMode（INIT → ▶ START → 循环，每圈调用一次 scheduler.run()）
   ▼
调度器每圈：① 调用所有已 register 子系统的 periodic()   ← 里程计在这里更新位置
            ② 执行正在跑的命令，跑完的移走
            ③ 空着的子系统补上它的默认命令（比如底盘读手柄）
   ▼
命令 ──用──▶ 子系统 ──▶ 电机 / 舵机 / 传感器
```

三条规则：
- 用不同子系统的命令**同时跑**：开车的同时抬臂。
- 新命令要用正忙的子系统，会**打断**旧命令（旧命令收到 `end(true)`），新命令接管；子系统空下来后默认命令自动接上。
- **命令组从开始到结束一直占着组里所有子系统**，哪怕当前这一步只用其中一个。

不用调度器也能写：`Mecanum TeleOp` 在循环里直接调 `drive.drive(前, 横, 转)`。

---

## 2. 快速上手：先把车开起来

### 2.1 装环境、部署

1. 装 **Android Studio 2025.1.3 或更新版**，打开**仓库根目录**（有 `gradlew` 的那层）。
2. Settings → Build Tools → Gradle → **Gradle JDK** 选 17 或更新（自带的 jbr-21 就行），点 **Sync Now**（第一次要联网）。
3. 用 USB 线连 Control Hub；或电脑连 Hub 的 Wi-Fi，在 Terminal 运行 `adb connect 192.168.43.1:5555`。
   - 提示找不到 adb 就写全路径：Mac `~/Library/Android/sdk/platform-tools/adb`，Windows `%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe`。
4. 运行配置选 `TeamCode`，点 Run ▶。驱动站 TeleOp 列表出现 `Mecanum TeleOp` 就成功了。

### 2.2 配置设备名

在驱动站 ⋮ → **Configure Robot** → New → **Scan**，按下表起名（必须和 `Constants` 一字不差），一路 Done → **Save**，确认顶部显示的是这个配置（不是就点 **Activate**）。

| 设备 | 配置成 | 默认名 |
|---|---|---|
| 左前 / 右前 / 左后 / 右后驱动电机 | 电机 | `FL` `FR` `RL` `RR` |
| 左、右平行死轮，后横向死轮 | 电机（死轮插在电机的编码器口上） | `odoLeft` `odoRight` `odoBack` |
| IMU | IMU（在 I2C Bus 0，扫描时一般自动生成） | `imu` |

- **IMU 不用另买、不用接线**，它就在 Control Hub / Expansion Hub 里面。
- 死轮最好插在没接驱动电机的端口（原因见第 2 步的警告）。
- 名字或类型不对，用到它的 OpMode 一 INIT 就报 `Unable to find a hardware device…`。

### 2.3 绑定手柄，开车

1. 绑定 1 号手柄：Logitech / Xbox 按住 **Start** 再按 **A**；PS4 按住 **Options** 再按 **×**。驱动站显示 User 1 就对了。
2. **先把车架空**（轮子离地），选 **`Mecanum TeleOp`** → INIT → ▶。左摇杆平移，右摇杆左右转向。
3. 轮子转反了先别急，第 1 步专门修这个。

### 2.4 驱动站上的 OpMode 一览

“全部”= 4 驱动电机 + 3 死轮 + `imu`，缺一个 INIT 就报错。

| 驱动站显示名 | 分组 | 用途 | 需要的硬件 |
|---|---|---|---|
| `Mecanum TeleOp` | Drive | 最简手动驾驶，车头为前 | 4 电机 |
| `Field-Centric TeleOp` | Drive | 场地相对驾驶，OPTIONS（Logitech / Xbox 为 Start）重设前方 | 4 电机 + `imu` |
| `My TeleOp` | Template | 手动模板 | 4 电机 |
| `Calib: Motor Direction` | Calibration | 标定 ① | 4 电机 |
| `Calib: Odometry` | Calibration | 标定 ② | 3 死轮 |
| `Calib: IMU` | Calibration | 标定 ③ | `imu` |
| `Calib: Strafe` | Calibration | 标定 ④ | 全部 |
| `Tuning` | Pedro Pathing | Pedro 标定套件 | 4 电机 + 3 死轮 |
| `Auto Example` | Auto | 走 24 英寸正方形，标定 ⑥ | 全部 |
| `Routine Auto（选路线）` | Auto | 跑路线编辑器做的路线 | 全部 |
| `My Auto` | Template | 自动模板 | 全部 |

比赛推荐 `Field-Centric TeleOp`：车头朝哪都一样，摇杆往前推车就往远离驾驶员的方向走。前提是 IMU 标好，按 ▶ 时车头对准场地前方。

---

## 3. 第一次上机：标定六步

**标定** = 跑小程序，把参数和这台真车对上号。按顺序做，**每步过关再做下一步**。

**开始前**：电脑连机器人 Wi-Fi，打开 FTC Dashboard `http://192.168.43.1:8080/dash`，在 Configuration 里展开 `Constants` 改值。**改完要提交**：数字按回车，勾选框点旁边的 Save。有的值立刻生效，有的要停止后重新 INIT，每步都写了。

| 步 | OpMode | 改哪些常数 |
|---|---|---|
| ① 电机方向 | `Calib: Motor Direction` | `FL/FR/RL/RR_REVERSED` |
| ② 死轮 | `Calib: Odometry` | `ODO_*_REVERSED`、`ODO_WHEEL_DIAMETER`、`TRACK_WIDTH`、`LATERAL_OFFSET` |
| ③ IMU | `Calib: IMU` | `IMU_LOGO_DIRECTION`、`IMU_USB_DIRECTION` |
| ④ 横移补偿 | `Calib: Strafe` | `STRAFE_MULTIPLIER` |
| ⑤ 验证场地驾驶 | `Field-Centric TeleOp` | 回查 ①③④ |
| ⑥ 自动 PID | `Auto Example` | `TRANSLATION_*`、`HEADING_*` |

### 第 1 步：电机方向

1. 车架空，跑 `Calib: Motor Direction`。按住 **A / B / X / Y** 分别只让 **FL / FR / RL / RR** 以功率 0.3 转。
2. **对**：每个轮子都向“前”转。
3. **不对**：翻那个轮子的 `*_REVERSED`（立刻生效）。按 A 转的不是左前轮，说明名字接错了，改配置或 `*_NAME`（重新 INIT）。

### 第 2 步：死轮

**死轮**是不驱动、只测距离的带编码器小轮。三轮配置用左右平行轮和后横向轮定位；两轮配置用前进轮、横移轮和 Hub IMU 定位。

两轮配置下，`Calib: Odometry` 显示 forward / strafe 读数。用 `ODO_FORWARD_*`、`ODO_STRAFE_*` 设置设备名和方向，按实测调 `ODO_FORWARD_Y_OFFSET`、`ODO_STRAFE_X_OFFSET`。`My Auto` 优先使用这两个定位轮，缺轮时读取四个驱动轮编码器，朝向都来自 Hub IMU。

三轮配置下跑 `Calib: Odometry`，朝向由左右轮计算。屏幕上 `pod left/right/back (in)` 是三个死轮各走了多少英寸，`pose` 是 x、y 和 h（朝向，度）。按 **A** 清零。

**查方向**（手推）：

| 动作 | 应该看到 | 不对就改 |
|---|---|---|
| 向前推 | `left`、`right` 都增大 | `ODO_LEFT_REVERSED` / `ODO_RIGHT_REVERSED` |
| 向右平推 | `back` 增大 | `ODO_BACK_REVERSED` |
| 原地逆时针转 | `h` 变大 | 前推正常但 `h` 变小：左右死轮接反了，改配置或 `ODO_LEFT_NAME` / `ODO_RIGHT_NAME`，**别**翻 `REVERSED` |

**查距离**：
- **直线**：沿卷尺推 48 英寸，`x` 应接近 48。不准就改 `THREE_POD_WHEEL_DIAMETER`：新值 ≈ 旧值 × 实际 ÷ 显示。
- **转一圈**：按 A，原地**逆时针**转一整圈，`h` 应回到 0° 附近（半圈时从 +180 跳到 −180 是正常的）。偏了就改 `TRACK_WIDTH`：新值 ≈ 旧值 × (360 + h) ÷ 360。
- **原地转不漂**：原地转几圈，`x`、`y` 应一直在 0 附近。跟着画圈就调 `LATERAL_OFFSET`（后死轮到旋转中心的前后距离，前正后负）：按 A，逆时针转 90°，新值 ≈ 旧值 − y。它只在转动时起作用，纯平移漂移和它无关。

`TRACK_WIDTH`、`LATERAL_OFFSET` 立刻生效；`ODO_*_REVERSED`、`THREE_POD_WHEEL_DIAMETER`、`ODO_*_NAME` 要重新 INIT。

> **警告：死轮和驱动电机共用端口时**，SDK 会按那个电机的方向给编码器读数取反。`Calib: Odometry` 不设电机方向，而其它程序会按 `*_REVERSED` 设。所以如果那个电机 `*_REVERSED = true`，这里标出的 `ODO_*_REVERSED` 要**再取反一次**。能分开接就分开接。

### 第 3 步：IMU

1. 跑 `Calib: IMU`，屏幕显示 `heading`，按住 **A** 归零。
2. **对**：**逆时针**转，heading 增大。
3. **不对**：改 `IMU_LOGO_DIRECTION`（Hub 上 REV logo 朝向）和 `IMU_USB_DIRECTION`（USB 口朝向），取值 `UP` `DOWN` `LEFT` `RIGHT` `FORWARD` `BACKWARD`，两者不能同轴。改完重新 INIT。

### 第 4 步：横移补偿

麦轮横移一般比前进慢。`STRAFE_MULTIPLIER` 把横移指令放大，让两者一样快：自动斜着走才是直线，场地驾驶斜推才准。

1. 先做完第 2、3 步。车前方和右侧各留约 30 英寸。
2. 跑 `Calib: Strafe`。按 **A** 往前开、按 **B** 往右横移（都是功率 0.4、1.25 秒），每测一次把车摆回来。屏幕显示两段距离和 `建议 STRAFE_MULTIPLIER`。
3. 把建议值填进 Dashboard（立刻生效），再按一次 B：横移距离应和前进距离差不多。最后抄回 `Constants.java`。

只认 0.5 ~ 2.0，超出会被当成 1.0（不补偿）。常见 1.05 ~ 1.25。

### 第 5 步：验证场地驾驶

1. 跑 `Field-Centric TeleOp`，车头对准场地前方再按 ▶。
2. **对**：随便转车，推前就往前、推右就往右。开歪了把车头摆正，按 **OPTIONS**（Logitech / Xbox 是 **Start**）重新归零。
3. **不对**：整体方向错回查 ①③，斜推偏回查 ④。

### 第 6 步：自动 PID

1. 跑 `Auto Example`：走一个 24 英寸正方形，(24, 0) → (24, 24) 并转到 90° → (0, 24) → 回 (0, 0) 转回 0°，每个角停 0.3 秒，每段超时 3 秒。前方和右侧各留 24 英寸加一个车身。
2. **对**：每个角都在超时前自己停稳；最后 `pose` 在 (0, 0, 0°) 附近（各 0.5 英寸、2° 以内）。
3. **不对**：调 `TRANSLATION_*`（走位）和 `HEADING_*`（转向），方法见 [7.4](#74-pid-调法)。这个程序 INIT 时就建好命令，改 PID 要重新 INIT。

---

## 4. 写自动

### 4.1 先选写法

| 写法 | 适合 | 原点 (0, 0) |
|---|---|---|
| **路线编辑器** + `Routine Auto（选路线）`（推荐） | 走点、等待、调用机构动作，不用写代码 | 场地中心；开局时里程计被设成路线的“起点” |
| **Java 命令组** | 要按传感器判断、分支 | 机器人开局位置（`odo.resetPosition()`） |
| **Pedro Pathing** | 走平滑曲线、追求速度 | 由 `setStartingPose` 决定，+Y 朝左 |

**单位**：坐标英寸；Java 里 `moveToPosition` 等的超时是**毫秒**，`WaitCommand` 和路线文件里的时间是**秒**；朝向一般用度，但 `odo.setPosition`、`odo.getHeading()`、`DashboardField.draw(...)` 和 Pedro 用**弧度**。

### 4.2 路线编辑器（推荐）

流程：在网页场地图上点出路线 → 导出 JSON → 放进 `TeamCode/src/main/assets/routines/` → 驱动站选 `Routine Auto（选路线）` 跑。

**打开**：双击仓库根目录的 `tools/route-editor/index.html`，没网也能用。默认显示 2026-27 BIOBUZZ 场地图（同目录的 `field-biobuzz-2026.webp`）。

**先约定方向**：编辑器里 ↑ 是 +X。全队约定一次 ↑ 指向真场地的哪面墙，以后不要改。图的方向和约定不一样，就在右边“场地图片”里旋转 / 翻转。也可以换自己的图（“选择图片…”或直接拖进页面）。

**画路线**：

| 操作 | 方法 |
|---|---|
| 设起点 | 点步骤列表最上面的“起点”填 X、Y、朝向，或拖场地上红色的“起”。比赛时车就摆在这里 |
| 加“走到” | 点场地空白处；新点插在选中的步骤后面 |
| 加等待 / 动作 / 同时执行 | 右侧“步骤”下的按钮；组里的步骤用组下面的“组里加” |
| 移动、转向 | 拖点；拖红色小圆点改朝向。按住 Shift 不吸附 |
| 键盘 | 方向键移 1 英寸（Shift 6 英寸），Q/E 转 15°，Delete 删除，Ctrl/⌘+Z 撤销 |

**四种步骤**：

| 步骤 | 对应命令 | 说明 |
|---|---|---|
| 走到 | `MoveToPositionCommand` | 默认是**停车点**：沿直线走到并停稳。勾“途经，不停车”就是**途经点**：不减速，进入 `PASS_RADIUS`（虚线圈）就开向下一个点 |
| 等待 | `WaitCommand` | 停几秒 |
| 动作 | `RoutineActions` 里登记的命令 | 按名字调用机构动作（见 6） |
| 同时执行 | 并行组 | “全部完成才继续”或“任一完成就停”（常配一个“等待”当超时） |

**规则**（机器人在 INIT 时也会检查）：
- 途经点后面必须**紧跟一个“走到”**，因为途经点结束时不停电机。
- 途经点不能进“同时执行”组；一个组最多一个“走到”。
- 比赛路线每个点都设超时，否则被挡住后面全卡住。

**预测线**：蓝色实线是预测轨迹，下方显示预计总时间（自动阶段 30 秒）。它假设已经做完横移补偿，所以线是直的；速度是估计值，以真车为准。改了 PID、容差或 `PASS_RADIUS`，要在“预览参数”里同步。

**放到机器人上跑**：
1. 顶部填文件名，点“复制 JSON”（本地打开时也可以“下载 .json”）。
2. 在 Android Studio 里新建 `TeamCode/src/main/assets/routines/<文件名>.json`，粘贴，部署。项目树 Android 视图里这个文件夹显示为 TeamCode › assets › routines，和 [`example_square.json`](../../../../../assets/routines/example_square.json) 在一起。
3. 驱动站选 `Routine Auto（选路线）` → INIT → 用 gamepad1 的 **dpad ↑↓** 选路线。屏幕列出每一步，有错直接说第几步错在哪；Dashboard 画出整条路线。
4. 按编辑器里“起”的位置和朝向摆车，按 ▶。车摆歪多少，整条路线就跟着歪多少。练习时没有完整场地也行，按起点朝向摆好、留够地方即可。

> 选中的路线只记到 Robot Controller App 重启为止。每场按 ▶ 前在 INIT 屏幕核对路线名。

**其它**：
- **临时试跑不重新编译**：`adb push xxx.json /sdcard/FIRST/routines/`。同名时机器人存储里的优先（INIT 显示“来源：机器人存储”），试完一定删掉：`adb shell rm /sdcard/FIRST/routines/xxx.json`。
- **固定一条路线**（比赛时不用选）：在 `opmode/` 里新建 `RedLeftAuto.java`：

  ```java
  package org.firstinspires.ftc.teamcode.opmode;

  import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

  @Autonomous(name = "Red Left", group = "Auto")
  public class RedLeftAuto extends RoutineAuto {
      public RedLeftAuto() { super("red_left.json"); }
  }
  ```
- **改已有路线**：编辑器只记得这台电脑上最后一条，真正的存档是 `assets/routines/` 里的文件。点“导入文件”或把 `.json` 拖进页面。

<details>
<summary>路线文件格式（手改 JSON 时看）</summary>

| 字段 | 说明 |
|---|---|
| 顶层 | `"format": "ftc-routine"`、`"version": 1`、`name`、`start: {x, y, heading}`、`steps: [...]`；每一步都要写 `"type"`（区分大小写） |
| `moveTo` | `x`、`y` 必填；`heading` 不写或 `null` = 不控制朝向；`timeout` 秒，0 = 不限时；`pass: true` = 途经点 |
| `wait` | `seconds`，必填 |
| `action` | `name`，须在 `RoutineActions` 登记 |
| `parallel` | `mode`：`all`（默认）或 `race`；`steps: [...]` |

完整说明在 [`routine/RoutineLoader.java`](routine/RoutineLoader.java) 顶部注释。下个赛季换默认场地图：把新图放进 `tools/route-editor/`，改 `index.html` 里 `DEFAULT_BG` 的 `src`。
</details>

### 4.3 用 Java 写命令组

可以复制 [`opmode/MyAuto.java`](opmode/MyAuto.java) 开始写。核心写法（在 `runOpMode()` 里）：

```java
DriveSubsystem drive = new DriveSubsystem(hardwareMap);
Odometry odo = new Odometry(hardwareMap);
RobotIMU imu = new RobotIMU(hardwareMap);
odo.setIMU(imu);                      // 朝向用 IMU，位置用死轮
Move move = new Move(drive);
CommandScheduler scheduler = new CommandScheduler();
scheduler.register(odo);              // 里程计每圈自动更新

Command routine = new SequentialCommandGroup(
        move.moveToPosition(odo, 24, 0, 0, 3000),   // 停车点 (24, 0)，朝向 0°，超时 3000 毫秒
        new WaitCommand(0.3),                       // 停 0.3 秒
        move.moveThrough(odo, 24, 24, 0, 3000),     // 途经点：不停车
        move.moveToPosition(odo, 0, 24, 90, 3000)   // 途经点后面必须紧跟走到
);

waitForStart();
imu.reset();
odo.resetPosition();                  // 开局位置 = (0, 0, 0°)
scheduler.schedule(routine);
while (opModeIsActive() && scheduler.isScheduled(routine)) {
    scheduler.run();                  // 每圈必须调一次
}
drive.stop();
```

- `moveToPosition(odo, x, y, 朝向, 超时)`：朝向填 `MoveToPositionCommand.KEEP_HEADING` 表示保持每一步开始时的朝向。`moveThrough(...)` 参数一样，是途经点。
- 想和编辑器一样用场地坐标：把 `resetPosition()` 换成 `odo.setPosition(起点x, 起点y, Math.toRadians(起点朝向))`。
- 一次性动作用 `new InstantCommand(() -> claw.open())`。

| 命令组 | 行为 | 典型用途 |
|---|---|---|
| `SequentialCommandGroup` | 一条接一条 | 分步动作 |
| `ParallelCommandGroup` | 同时做，**全部**完成才结束 | 边走边抬臂 |
| `ParallelRaceGroup` | 同时做，**任一**完成就停其余 | 配 `WaitCommand` 做超时 |

> 并行组里的命令不能用同一个子系统（比如两个走到），否则一 INIT 就报 `IllegalArgumentException`。

<details>
<summary>按距离 / 按时间走（不用里程计）</summary>

```java
Encoder frEncoder = new Encoder(hardwareMap.get(DcMotor.class, Constants.FR_NAME),
        Constants.ticksToInches(1));            // 按驱动电机换算
move.moveDistance(frEncoder, -24, 0, 0, 3000);  // 沿 0°（前）走 -24 英寸 = 后退 24
move.moveSpeedTime(0.5, 1.0, 90, 0);            // 功率 0.5 向右横移 1 秒
```

- `moveDistance(编码器, 距离, 方向, 转向功率, 超时毫秒)`：方向 0 前、90 右、180 后、270 左。车朝“方向”移动时编码器读数必须增大，否则越走越远。只写 `new Encoder(motor)` 会按死轮换算，距离会差几十倍。
- 这两个命令不受 `MAX_MOTOR_POWER` 限制，也不保持朝向。`moveDistance` 用 `DRIVE_KP/KI/KD` 和 `DISTANCE_TOLERANCE`。
</details>

### 4.4 走到点是怎么走的

编辑器的“走到”和 Java 的 `moveToPosition` / `moveThrough` 都是 `MoveToPositionCommand`：

- **走直线**：X、Y 两个 PID 的输出当成一个向量整体限速，方向始终对准目标。
- **限速**：最忙的轮子功率（|前进| + |横移| × `STRAFE_MULTIPLIER` + |转向|）不超过 `MAX_MOTOR_POWER`，转向也算在内。
- **停车点**：靠近后 PID 减速；X、Y 误差各自小于 `POSITION_TOLERANCE`、朝向误差小于 `HEADING_TOLERANCE`，并连续保持 `POSITION_SETTLING_MS`，才算到位，然后停电机。
- **途经点**：一直以 `MAX_MOTOR_POWER` 开，进入 `PASS_RADIUS` 就结束，电机不停，交给下一条命令。
- **超时**：只放弃这一步，从当前位置接着做下一步，整条自动不停。超时填 0 又到不了，后面全卡住。

---

## 5. 手动驾驶和按键

### 5.1 边沿检测：`GamepadEx`

循环每秒跑几十圈，按住 A 时每一圈 `gamepad1.a` 都是 `true`，所以 `if (gamepad1.a) reset();` 按一下会执行几十次。[`GamepadEx`](input/GamepadEx.java) 只在“刚按下 / 刚松开”的那一瞬触发；[`Toggle`](input/Toggle.java) 做“按一下切换一次”：

```java
GamepadEx g = new GamepadEx(gamepad1);
Toggle slow = new Toggle();
waitForStart();
while (opModeIsActive()) {
    g.readButtons();                                    // 每圈先拍快照，只调一次
    if (g.wasJustPressed(GamepadEx.Button.A)) { /* 按一次只执行一次 */ }
    if (g.isDown(GamepadEx.Button.RIGHT_BUMPER)) { /* 按住期间每圈执行 */ }
    boolean isSlow = slow.update(g.wasJustPressed(GamepadEx.Button.LEFT_BUMPER));
    double scale = isSlow ? 0.66 : 1.0;                // 慢速档（推满约 40% 功率）
    drive.drive(-g.leftStickY() * scale, g.leftStickX() * scale, -g.rightStickX() * scale);
}
```

- 摇杆往上推 Y 是负数，所以前进写 `-g.leftStickY()`；转向也要取反。
- `drive.drive(...)` 会先做死区和平方曲线，所以摇杆乘 0.66 才是约 40% 功率，乘 0.4 只有约 12%。
- `OPTIONS` 和 `START` 是同一个实体键，只绑其中一个。

### 5.2 交给调度器：按键绑定和默认命令

这是 `Field-Centric TeleOp` 的写法：

```java
DriveSubsystem drive = new DriveSubsystem(hardwareMap);
RobotIMU imu = new RobotIMU(hardwareMap);
GamepadEx driver = new GamepadEx(gamepad1);
CommandScheduler scheduler = new CommandScheduler();

// 默认命令：底盘空闲时读手柄开车（传 imu = 场地相对，传 null = 车头为前）
scheduler.setDefaultCommand(drive, new DefaultDriveCommand(drive, gamepad1, imu));
scheduler.whenPressed(driver, GamepadEx.Button.OPTIONS, new InstantCommand(imu::reset));

waitForStart();
imu.reset();                          // 开局车头方向 = 场地前方
while (opModeIsActive()) {
    scheduler.run();                  // 同时检查按键绑定
}
scheduler.cancelAll();
drive.stop();
```

- `whenPressed`：按下时启动一次；`whileHeld`：按住期间运行，松开取消。
- **用了按键绑定就不要自己调 `readButtons()`**，调度器替你调了，再调一次会吃掉按键。
- **场地相对驾驶开局一定要 `imu.reset()`**，否则“前方”是上次留下的朝向。

---

## 6. 新赛季加机构

套路固定，**框架不用改**。下面以“手臂”为例，`ArmSubsystem`、`ArmToCommand`、`ARM_*`、`"armMotor"`、`"armPot"` 都是示意名字，要自己写。import 提示：红字按 Alt+Enter（Mac：Option+Enter）；`Constants` 选 `org.firstinspires.ftc.teamcode.utils.Constants`。

**1. 写子系统**：复制 [`subsystem/ExampleSubsystem.java`](subsystem/ExampleSubsystem.java) 为 `subsystem/ArmSubsystem.java`，接上真硬件：

```java
public class ArmSubsystem implements Subsystem {
    private final DcMotor motor;
    private final Potentiometer sensor;
    private final PID pid = new PID(Constants.ARM_KP, Constants.ARM_KI, Constants.ARM_KD);
    private double target;
    private boolean active;
    private long lastTime = System.currentTimeMillis();

    public ArmSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, "armMotor");
        sensor = new Potentiometer(hardwareMap.get(AnalogInput.class, "armPot"));
    }

    public void setTarget(double inches) { target = inches; active = true; }

    public boolean atTarget() { return Math.abs(target - sensor.getDistance()) < 0.5; }

    @Override
    public void periodic() {          // 调度器每圈调用，PID 在这里保持位置
        long now = System.currentTimeMillis();
        double dt = (now - lastTime) / 1000.0;
        lastTime = now;
        if (active) {
            motor.setPower(pid.update(target, sensor.getDistance(), dt));
        }
    }
}
```

模板里的坑：
- `new Potentiometer()`（无参数）是模拟模式，永远读 0。真电位器在配置里配成 **Analog Input**，像上面那样传进去。
- `new PID()`（无参数）用的是底盘的 `DRIVE_*`，要换成自己的常数。
- 电机带编码器的机构用 `new Encoder(电机, 每tick多少英寸)`，读数用 `getInches()`。**不要**只写 `new Encoder(motor)`，那是按死轮换算的。
- **先确认方向再开 PID**：正功率必须让读数变大，否则 PID 会满功率把手臂顶到限位。第一次试时先 `pid.setOutputLimits(-0.3, 0.3);` 限小功率。

**2. 在 `Constants` 加参数**：

```java
public static double ARM_KP = 0.05;
public static double ARM_KI = 0.0;
public static double ARM_KD = 0.0;
public static double ARM_HIGH = 20.0;   // 英寸
```

`ARM_KP` 等只在 INIT 建子系统时读一次；想在 Dashboard 上边跑边调，就在 `periodic()` 开头加 `pid.setCoefficients(Constants.ARM_KP, Constants.ARM_KI, Constants.ARM_KD);`。

**3. 写命令** `command/ArmToCommand.java`：

```java
public class ArmToCommand implements Command {
    private final ArmSubsystem arm;
    private final double target;

    public ArmToCommand(ArmSubsystem arm, double target) {
        this.arm = arm;
        this.target = target;
    }

    @Override public void initialize() { arm.setTarget(target); }
    @Override public void execute() { }
    @Override public boolean isFinished() { return arm.atTarget(); }
    @Override public void end(boolean interrupted) { }   // 到位后 periodic() 继续保持
    @Override public Set<Subsystem> getRequirements() { return Collections.singleton(arm); }
}
```

> **动作可能永远到不了位**：只有 KP 时，手臂顶着重力会停在差一点的地方，`atTarget()` 一直是 false，路线就卡住（路线里的动作没有超时）。解决：把动作和一个“等待”放进“同时执行 · 任一完成就停”组当超时，或者加 `ARM_KI`（KI 至少等于保持手臂需要的功率）。

**4. TeleOp 里绑按键**（放在 `waitForStart()` 前面）：

```java
ArmSubsystem arm = new ArmSubsystem(hardwareMap);
scheduler.register(arm);              // 不 register，periodic() 不会被调用，PID 不跑
scheduler.whenPressed(driver, GamepadEx.Button.Y, new ArmToCommand(arm, Constants.ARM_HIGH));
```

**5. 在 [`routine/RoutineActions.java`](routine/RoutineActions.java) 里按名字登记**，路线里的“动作”才能用：

```java
public static void register(RoutineContext context, HardwareMap hardwareMap) {
    ArmSubsystem arm = new ArmSubsystem(hardwareMap);
    context.addSubsystem(arm);   // Routine Auto 有自己的调度器，靠这句 register
    context.addAction("armHigh", () -> new ArmToCommand(arm, Constants.ARM_HIGH));
}
```

第二个参数一定写成 `() -> new ...`：同一动作在一条路线里可能出现好几次，每次要一条新命令。名字区分大小写。

**6. 在路线编辑器右侧“动作名单”里加同样的名字**（一行一个），编辑“动作”步骤时就能从下拉里选。

---

## 7. 调参参考：Constants 一览

所有字段在 [`utils/Constants.java`](utils/Constants.java)，都能在 Dashboard 上改。最后一列说明在 Dashboard 改了之后什么时候生效：**立刻** = 每圈都读；**重新 INIT** = 要停止再 INIT；**建命令时** = `Routine Auto（选路线）` 按 ▶ 才建命令，INIT 期间改就有效，`Auto Example`、`My Auto` 要重新 INIT。

### 7.1 设备、方向和死轮

| 名字 | 默认值 | 作用 | 生效 |
|---|---|---|---|
| `FL_NAME` `FR_NAME` `RL_NAME` `RR_NAME` | `"FL"` `"FR"` `"RL"` `"RR"` | 驱动电机配置名 | 重新 INIT |
| `ODO_LEFT_NAME` `ODO_RIGHT_NAME` `ODO_BACK_NAME` | `"odoLeft"` `"odoRight"` `"odoBack"` | 死轮配置名 | 重新 INIT |
| `IMU_NAME` | `"imu"` | IMU 配置名 | 重新 INIT |
| `FL/FR/RL/RR_REVERSED` | `true` `false` `false` `true` | 标定 ①：正功率向前 | 立刻 |
| `ODO_LEFT/RIGHT/BACK_REVERSED` | `false` `true` `false` | 标定 ② | 重新 INIT |
| `THREE_POD_TICKS_PER_REVOLUTION` | `8192.0` | 三轮配置编码器每转 tick 数 | 重新 INIT |
| `THREE_POD_WHEEL_DIAMETER` | `1.37795` 英寸 | 三轮配置死轮直径（35 mm） | 重新 INIT |
| `ODO_TICKS_PER_REVOLUTION` | `2000.0` | 两轮 goBILDA 编码器每转 tick 数 | 重新 INIT |
| `ODO_WHEEL_DIAMETER` | `32.0 / 25.4` 英寸 | 两轮配置死轮直径（32 mm） | 重新 INIT |
| `TRACK_WIDTH` | `14.2` 英寸 | 左右死轮间距；只在不用 IMU 时影响朝向（`Calib: Odometry`、Pedro） | 立刻 |
| `LATERAL_OFFSET` | `-6.5` 英寸 | 后死轮到旋转中心的前后距离，前正后负 | 立刻 |
| `IMU_LOGO_DIRECTION` `IMU_USB_DIRECTION` | `"UP"` `"FORWARD"` | 标定 ③：Hub 安装方向 | 重新 INIT |
| `STRAFE_MULTIPLIER` | `1.0` | 标定 ④：横移补偿，只认 0.5~2.0；手动和自动都用，Pedro 不用 | 立刻 |

### 7.2 自动走位

| 名字 | 默认值 | 作用 | 生效 |
|---|---|---|---|
| `TRANSLATION_KP/KI/KD` | `0.8` `0` `0.1` | X、Y 走位 PID（误差单位：英寸） | 建命令时 |
| `HEADING_KP/KI/KD` | `0.8` `0` `0.1` | 转向 PID（误差单位：度） | 建命令时 |
| `POSITION_TOLERANCE` | `0.5` 英寸 | 停车点 X、Y 各自的容差 | 立刻 |
| `HEADING_TOLERANCE` | `2.0` 度 | 停车点朝向容差 | 立刻 |
| `POSITION_SETTLING_MS` | `150` 毫秒 | 在容差内连续保持多久算到位 | 立刻 |
| `PASS_RADIUS` | `6.0` 英寸 | 途经点半径：太小在点附近绕圈，太大切角；必须大于 0 | 建命令时 |
| `MAX_MOTOR_POWER` | `1.0` | 自动走位的最高功率（转向也算），想让自动慢点就调小。合法范围 (0, 1]，超出在走位里按 1.0 算，Pedro 直接报错 | 立刻 |

### 7.3 手感和其它

| 名字 | 默认值 | 作用 | 生效 |
|---|---|---|---|
| `DEADZONE` | `0.08` | 摇杆死区（只影响手动） | 重新 INIT |
| `CURVE_POWER` | `2.0` | 输入曲线，> 1 低速更细（只影响手动） | 重新 INIT |
| `MAX_ACCELERATION` | `5.0` 功率/秒 | 加速度限制，约 0.2 秒到满功率（只影响手动） | 立刻 |
| `DRIVE_SLEW_ENABLED` | `true` | 加速度限制开关（只影响手动） | 重新 INIT |
| `DRIVE_KP/KI/KD` | `0.8` `0` `0.1` | `moveDistance` 的 PID，也是 `new PID()` 的默认值 | 建命令时 |
| `DISTANCE_TOLERANCE` | `0.1` 英寸 | `moveDistance` 到位容差 | 立刻 |
| `PID_MIN/MAX_OUTPUT` | `-1.0` `1.0` | PID 输出限幅 | 建 PID 时 |
| `PID_MIN/MAX_INTEGRAL` | `-1.0` `1.0` | 积分上下限，防积分饱和 | 建 PID 时 |
| `ROBOT_RADIUS` | `7.1` 英寸 | Dashboard 上机器人圆的半径 | 立刻 |
| `POTENTIOMETER_MAX_DISTANCE` `_DEFAULT_OFFSET` | `24.0` `0.0` 英寸 | 电位器满行程 / 零点 | 建电位器时 |
| `TICKS_PER_REVOLUTION` `WHEEL_DIAMETER` | `537.7` `3.77953` 英寸 | 驱动电机编码器规格；只有自己按 4.3 建 `Encoder` 时才用到 | — |

`MIN_MOTOR_POWER`、`UPDATE_INTERVAL_MS`、`ROBOT_LENGTH`、`ROBOT_WIDTH`、`CAMERA_*` 是预留的，目前没有代码读取。

### 7.4 PID 调法

PID 按误差（目标 − 当前）算功率：P 按误差大小推，I 补长期差的一点点，D 抑制来回晃。

1. 先 `KI = KD = 0`，`KP` 从小值开始：走位从 0.05 起，转向从 0.01 起，每次乘 1.5～2，直到在目标附近**刚开始来回晃**。默认的 0.8 很可能偏大（差 1.25 英寸 / 1.25° 就满功率），别从 0.8 往上加。
2. 加 `KD` 压住来回晃，从小值加起。
3. 总是差一点进不了容差，再加一点 `KI`。积分被限制在 ±1.0，所以 I 项最多补 KI × 1.0 的功率。
4. 平移和转向**分开调**。方便的做法：用路线编辑器做两条短路线（只往前走 24 英寸 / 只原地转 90°），用 `Routine Auto（选路线）` 跑，INIT 期间在 Dashboard 改 PID、按 ▶ 就生效；在 Dashboard 的 Graph 里看 `x (in)` 或 `heading (deg)` 曲线判断过冲和来回晃。
5. 调好抄回 `Constants.java`。

---

## 8. 调试工具：FTC Dashboard 和 telemetry

### 8.1 FTC Dashboard

电脑连机器人 Wi-Fi，浏览器打开 **`http://192.168.43.1:8080/dash`**。

- **实时改参数**：右边的 Configuration 里展开 `Constants`。改完按回车（勾选框点 Save）才会发给机器人；值只在内存里，调好抄回 `Constants.java`。
- **看位姿**：圆 = 机器人，线 = 车头，绿圈 = 目标点，灰线 = 路线。方向和路线编辑器一致（↑ +X、→ +Y），车往右移画面也往右。
- **底图不是今年的场地**：Dashboard 自带的是上赛季的图，只看网格和坐标（每格 24 英寸，(0, 0) 在中心）。
- Graph 里能看 `x (in)`、`y (in)`、`heading (deg)` 曲线。
- 已接好的：`Calib: Odometry`、`Auto Example`、`Routine Auto（选路线）`。

自己的 OpMode 用 [`DashboardField`](utils/DashboardField.java)：

```java
DashboardField field = new DashboardField();
// 每圈（里程计已 register 给调度器时，不用再手动 updatePosition()）：
scheduler.run();
field.draw(odometry);
// 带目标点 / 整条路线，朝向用弧度（odometry.getHeading()）：
field.draw(x, y, headingRad, targetX, targetY);
field.drawRoute(x, y, headingRad, waypoints);   // waypoints: List<double[]>，第一项是起点
```

### 8.2 telemetry

telemetry 是驱动站屏幕上的文字，不用电脑也能看。`telemetry.addData("名字", 值)` 加一行，每圈最后调 `telemetry.update()` 才会显示。

---

### AprilTag

将摄像头配置为 `Webcam 1`，运行 `Test: AprilTag` 查看检测结果。`Test: Aiming Subsystem` 用于测试机器人对场地标签的转向对齐和机构响应。主车手动程序是 `My TeleOp For Primary Robot`，里面带自动瞄准：按 ▶ 之前十字键 左 = 红队、右 = 蓝队；比赛中按住左扳机，舵机带着摄像头自动对准自己联盟的篮子口，松开后用十字键左 / 右手动转（键位都在 `Controls.java`）。调瞄准参数用 `Test: Aim + Shooter Tuning`。

---

## 9. Pedro Pathing（进阶，可选）

[Pedro Pathing](https://pedropathing.com) 是开源路径跟随库，能沿平滑曲线跑，比我们的点到点更快。不用可以跳过这节。

### 9.1 已经配好了什么

- `TeamCode/build.gradle`：依赖 `com.pedropathing:ftc:2.1.2`、`com.pedropathing:telemetry:1.0.0`、`com.bylazar:fullpanels:1.0.12`。
- `build.common.gradle`：`compileSdkVersion` 是 34，因为 Panels（`fullpanels`）依赖的 androidx 库要求 ≥ 34。
- [`pedroPathing/Constants.java`](pedroPathing/Constants.java)：`createFollower(hardwareMap)` 从 `utils/Constants` 读电机名、方向、死轮几何，建出 `Follower`。
- [`pedroPathing/Tuning.java`](pedroPathing/Tuning.java)：驱动站上的 `Tuning`，Pedro 官方标定套件。
- **Panels** 是 Pedro 配套的网页面板：`http://192.168.43.1:8001`。跑 Tuning 时机器人和路径画在这里。

### 9.2 两条规矩

- **一个 OpMode 里只用一套底盘控制**：Pedro 的 `Follower`，或我们的 `DriveSubsystem` + `Odometry`，不要混用。
- **Y 取反**：Pedro 的 +Y 朝左。从编辑器或我们代码抄来的点用 `PoseCoordinates.toPedro(x, y, 朝向弧度)` 转换；反过来用 `PoseCoordinates.fromPedro(pose)`。

### 9.3 上车标定：数字写到哪里

跑 **`Tuning`**，按驱动站菜单顺序做：Localization → Automatic → Manual → Tests。注意 pedropathing.com 现在是 Pedro 3 的文档，和我们用的 2.1.2 对不上，只作参考。

> **定位参数不要写进 `pedroPathing/Constants.java`**：每次 `createFollower()`（包括每次打开 `Tuning`）都会用 `utils/Constants` 把它们覆盖掉。

| 标定结果 | 写到哪里 |
|---|---|
| 死轮刻度、方向和偏移 | `utils/Constants`。Pedro 检测到三个定位轮时用 `TRACK_WIDTH`、`LATERAL_OFFSET`，两轮配置用 `ODO_FORWARD_Y_OFFSET`、`ODO_STRAFE_X_OFFSET` 和 Hub IMU。 |
| xVelocity、yVelocity | `pedroPathing/Constants.java` 的 `driveConstants` |
| 零功率加速度、质量、各 PIDF | `pedroPathing/Constants.java` 的 `followerConstants` |
| 路径约束 | `pedroPathing/Constants.java` 的 `pathConstraints` |

<details>
<summary>Localization 几个 Tuner 的具体换算</summary>

- **Forward / Lateral Tuner**：屏幕上的 Multiplier 不能直接用（本仓库的 Tuning 起点是 (72, 72)，没减掉）。看 Distance Moved：向前推 48 英寸，实际距离 = Distance Moved − 72；向右推 48 英寸，实际距离 = 72 − Distance Moved。新轮径 = 旧值 × 48 ÷ 实际距离。两轮用 `ODO_WHEEL_DIAMETER`，三轮用 `THREE_POD_WHEEL_DIAMETER`。
- **Turn Tuner（三轮）**：原地逆时针转整一圈，看 `Total Angle`（弧度，应为 6.283）。新 `TRACK_WIDTH` = 旧值 × Total Angle ÷ 6.283，改完重新 INIT。
- **Offsets Tuner（三轮）**：先把 `LATERAL_OFFSET` 改成 0 并重新 INIT，原地转 180°，屏幕上的 strafeX 就是新的 `LATERAL_OFFSET`。
- 跑测速的 Tuner 前确认 `MAX_MOTOR_POWER` = 1.0，否则测出的速度偏小。
</details>

<details>
<summary>示例自动（标好以后，存成 <code>pedroPathing/PedroAutoExample.java</code>）</summary>

```java
package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Pedro Auto Example", group = "Auto")
public class PedroAutoExample extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.createFollower(hardwareMap);   // pedroPathing.Constants
        Pose startPose = PoseCoordinates.toPedro(0, 0, Math.toRadians(0));
        Pose endPose = PoseCoordinates.toPedro(24, 24, Math.toRadians(90)); // 前 24、右 24
        follower.setStartingPose(startPose);

        PathChain path = follower.pathBuilder()
                .addPath(new BezierLine(startPose, endPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), endPose.getHeading())
                .build();

        waitForStart();
        follower.followPath(path, true);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            double[] p = PoseCoordinates.fromPedro(follower.getPose());   // 转回 +Y 右
            telemetry.addData("pose", "x %.1f  y %.1f  h %.1f", p[0], p[1], Math.toDegrees(p[2]));
            telemetry.update();
        }
    }
}
```
</details>

---

## 10. 开发环境、版本与测试

### 10.1 版本和环境

| 项 | 版本 / 要求 | 注意 |
|---|---|---|
| FTC SDK | 11.2.1 | 驱动站 App 也要用 11.2.x |
| 构建 | Android Gradle Plugin 8.13.2、Gradle 9.1.0、compileSdk 34 | 要 JDK 17 或更新；Android Studio 2025.1.3 或更新 |
| Java 语法 | **Java 8** | 能用 lambda、`imu::reset`；**不能**用 `var`、`record`、`switch ->` |
| 运行环境 | Control Hub 是 **Android 7（API 25）** | 别用 API 26+ 的方法（如 `String.join`、`java.nio.file.Files`），编译能过、上车会崩 |
| 驱动站 | 平时可以用安卓手机装 Driver Station App 练习 | 比赛用规则允许的设备（以当季规则为准） |

### 10.2 跑测试

`TeamCode/src/test/java` 里是**不需要机器人**的 JUnit 测试。改完代码、提交之前，在仓库根目录跑一遍（Windows 用 `gradlew.bat`）：

```bash
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

也可以在 Android Studio 里右键 `TeamCode/src/test/java` → Run Tests。失败报告在 `TeamCode/build/reports/tests/testDebugUnitTest/index.html`。每次 push 和 pull request，GitHub Actions 的 “TeamCode CI” 会自动跑同一条命令。

---

## 11. 常见问题

**开车和硬件**

| 症状 | 原因 → 怎么改 |
|---|---|
| 摇杆没反应 | 手柄没绑定 → Start + A（PS4：Options + ×） |
| INIT 报 `Unable to find a hardware device…` | 配置的名字 / 类型和 `*_NAME` 不符，或没配 `imu` → 2.2 |
| INIT 报 `IllegalArgumentException`（`No enum constant…`） | `IMU_LOGO_DIRECTION` / `IMU_USB_DIRECTION` 拼错或同轴 → 第 3 步 |
| 推前进有轮子往后转 / 原地打转 | 轮子方向反 → 第 1 步 |
| 横移比前进慢 / 斜着走成弧线 | 没做横移补偿 → 第 4 步 |
| 场地相对方向不对 | IMU 方向错；按 ▶ 时车头没对准前方（摆正后按 OPTIONS / Start）；自己的 OpMode 忘了 `imu.reset()` |
| 按一下触发好多次 | 直接读了 `gamepad1.a` → 用 `wasJustPressed`；用了按键绑定又自己调 `readButtons()` → 删掉 |

**标定**

| 症状 | 原因 → 怎么改 |
|---|---|
| 里程计 x / y 方向反 | `ODO_*_REVERSED`，改完重新 INIT |
| 走直线距离不准 | `ODO_WHEEL_DIAMETER` |
| 转一圈 `h` 不回 0 | `TRACK_WIDTH`（只影响不用 IMU 的场合：`Calib: Odometry` 和 Pedro） |
| 原地转圈时 x / y 跟着漂 | `LATERAL_OFFSET` |
| 纯平移时位置漂 | 死轮方向、换算或打滑，和 `LATERAL_OFFSET` 无关 |
| `Calib: Odometry` 里都对，自动里方向反了 | 死轮和驱动电机共用端口 → 第 2 步警告 |

**自动**

| 症状 | 原因 → 怎么改 |
|---|---|
| 冲过头、来回晃 / 慢吞吞到不了 | `KP` 太大 / 太小 → 7.4 |
| 改了 PID / `PASS_RADIUS` 没效果 | 命令在 INIT 时已建好 → 重新 INIT（`Routine Auto` 在 INIT 期间改就行） |
| 一直卡在某一步 | 超时为 0 又到不了 → 设超时 |
| 途经点附近绕圈 / 切角太多 | `PASS_RADIUS` 调大 / 调小 |
| 自动太快、打滑 | 调小 `MAX_MOTOR_POWER` |
| 并行组一 INIT 就报 `IllegalArgumentException` | 组里两个命令用同一子系统 |

**路线文件**

| 症状 | 原因 → 怎么改 |
|---|---|
| 列表里看不到我的路线 | 不在 `TeamCode/src/main/assets/routines/`、不是 `.json`，或没重新部署 |
| “程序里没有叫 X 的动作” | 去 `RoutineActions.java` 登记（区分大小写） |
| 改了路线，跑的还是旧的 | 看 INIT 屏幕上的“来源”：`APK` → 没重新部署；“机器人存储” → `/sdcard/FIRST/routines/` 里有同名文件，删掉 |
| 途经点报错 | 途经点在最后、在等待 / 动作前，或在组里 → 改成停车点，或后面加“走到” |

**编译和部署**

| 症状 | 原因 → 怎么改 |
|---|---|
| `var`、`record`、`switch ->` 编译报错 | 只能用 Java 8 语法 |
| 编译通过，上车一跑就崩（`NoSuchMethodError`） | 用了 API 26+ 的方法 → 10.1 |
| 找不到 `com.pedropathing` | 联网重新 Sync |
| 按 Pedro 官方文档改了参数没变化 | 被 `createFollower()` 覆盖了 → 改 `utils/Constants`（9.3） |

---

## 12. 附录：项目结构和词汇表

### 12.1 项目结构

最常打开：`utils/Constants.java`（数字）、`opmode/`（程序）、`routine/RoutineActions.java`（登记动作）、`subsystem/ExampleSubsystem.java`（机构模板）、仓库根目录的 `tools/route-editor/index.html`（路线编辑器）。

<details>
<summary>完整文件树（从仓库根目录算）</summary>

```
（仓库根目录）
├─ TeamCode/
│  ├─ build.gradle                    依赖：Dashboard、Pedro、JUnit
│  └─ src/
│     ├─ main/
│     │  ├─ assets/routines/example_square.json    示例路线（24 英寸正方形）
│     │  └─ java/org/firstinspires/ftc/teamcode/
│     │     ├─ ROBOT_GUIDE.md（本手册）
│     │     ├─ opmode/        MecanumTeleOp  FieldCentricTeleOp  MyTeleOp
│     │     │                 MotorDirectionTest  OdometryTest  ImuTest  StrafeCalibration
│     │     │                 AutoExample  RoutineAuto  MyAuto
│     │     ├─ command/       Command  CommandScheduler  DefaultDriveCommand  Move
│     │     │                 MoveToPositionCommand  MoveDistanceCommand  MoveSpeedTimeCommand
│     │     │                 SequentialCommandGroup  ParallelCommandGroup  ParallelRaceGroup
│     │     │                 WaitCommand  InstantCommand
│     │     ├─ subsystem/     Subsystem  DriveSubsystem  ExampleSubsystem
│     │     ├─ control/       TeleOpController（指令 → 四轮功率，含横移补偿）  PID
│     │     ├─ hardware/      DriveHardware  DriveMath（麦轮解算、坐标旋转）
│     │     ├─ input/         GamepadEx  Toggle  InputProcessor（死区 + 曲线）
│     │     ├─ sensor/        Odometry  Encoder  RobotIMU  Potentiometer
│     │     ├─ routine/       RoutineLoader  RoutineActions  RoutineFiles
│     │     │                 RoutineContext  LoadedRoutine  RoutineException
│     │     ├─ utils/         Constants  DashboardField  MathUtils  SlewRateLimiter
│     │     └─ pedroPathing/  Constants  PoseCoordinates  Tuning
│     └─ test/java/…          JUnit 测试
├─ tools/route-editor/  index.html（路线编辑器）  field-biobuzz-2026.webp（默认场地图）
├─ FtcRobotController/          FTC 官方 SDK 模块和示例，一般不改
├─ doc/PROJECT_MINDMAP.md       另一份代码结构图（较旧，以本手册为准）
├─ build.gradle  build.common.gradle  build.dependencies.gradle  settings.gradle
└─ .github/workflows/teamcode-ci.yml  CI 配置
```
</details>

### 12.2 词汇表

| 词 | 意思 |
|---|---|
| OpMode | 驱动站上能运行的一个程序；TeleOp = 手动，Autonomous = 自动（30 秒） |
| INIT / ▶ START | 先按 INIT 初始化（建对象、选路线），再按 ▶ 开始 |
| 驱动站 / Control Hub | 驾驶员用的设备和 App / 机器人上跑我们代码的主控（里面有 IMU） |
| 麦轮 / 横移 | 能横移的全向轮 / 不转头、整车左右平移 |
| 编码器 / 死轮 | 测轮子转了多少的传感器（单位 tick）/ 不驱动、只测量的带编码器小轮 |
| IMU | Hub 里的陀螺仪，测朝向 |
| 里程计 / 位姿 | 用死轮推算位置的程序 / x、y 加朝向 |
| 场地相对 / 车头相对 | 摇杆方向相对场地 / 相对车头 |
| 标定 | 跑 `Calib:` 程序，把参数和真车对上号 |
| 子系统 / 命令 / 调度器 | 一个机构 / 一件要做的事 / 每圈安排命令、保证一个子系统只归一条命令 |
| 默认命令 | 子系统空闲时自动运行的命令 |
| 命令组 | 把几条命令组合成一条：顺序、并行、竞速 |
| 停车点 / 途经点 | 停稳才算完成的“走到” / 不停车、进 `PASS_RADIUS` 就开向下一点的“走到” |
| 容差 / 稳定时间 | 离目标多近算到 / 在容差内要连续保持多久 |
| PID | 按误差自动调功率去够目标的闭环控制 |
| 死区 / 加速度限制 | 摇杆小偏移当 0 / 限制功率每秒最多变多少（都只用于手动） |
| 边沿检测 | 只在按下（或松开）那一瞬间触发一次 |
| telemetry | 驱动站屏幕上的文字输出 |
| FTC Dashboard / Panels | 浏览器调试面板 / Pedro 配套的网页面板 |
