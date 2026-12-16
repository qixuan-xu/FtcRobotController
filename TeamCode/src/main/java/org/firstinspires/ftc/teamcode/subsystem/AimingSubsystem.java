package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.GoalBearing;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.utils.TurretSpeedFile;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.function.DoubleSupplier;

/**
 * 自动瞄准与视觉对准子系统 (AimingSubsystem)。
 *
 * <p>核心功能：
 * <ol>
 *   <li><b>视觉目标追踪</b>：基于 {@link AprilTagVision} 识别指定 ID（或一组 ID / 任意 Tag）的 AprilTag 目标。</li>
 *   <li><b>瞄准篮子口</b>：{@link #setTargetClusters} 瞄准标签组而不是单张标签，标签组的原点就是篮子口中心。
 *       名字不在列表里的（别的联盟）不选，看到多个就选更高的（见 {@link BasketSelector}）。
 *       要用标签库里带标签组的版本（{@code AprilTagGameDatabase.getCurrentGameTagLibrary()}）建视觉。</li>
 *   <li><b>底盘自动对准</b>：使用 PID 控制器根据目标的 bearing（角度偏角）计算转向功率，使底盘旋转对准目标中心。</li>
 *   <li><b>舵机自动对准</b>：瞄准舵机是<b>连续旋转舵机</b>，用 setPosition 驱动——位置等于停止位置（默认 0.5）时不转，
 *       高于它往一边转、低于它往另一边转，离得越远转得越快，<b>位置是转速不是角度</b>。
 *       {@link #setServoAimActive(boolean)} 打开后，同一个 PID 的输出不再给底盘，而是变成舵机转速：
 *       位置 = 停止位置 ± max(|输出| × {@link #setServoAimSpeed(double)}, 起转偏移)；输出为 0（没看到目标或已对准）就停。
 *       摄像头必须装在随舵机一起转的机构上，bearing 才会随舵机变小（闭环）。方向不对就 {@link #setServoReversed(boolean)}。</li>
 *   <li><b>自动俯仰控制</b>：结合距离（range）自动调节发射俯仰角舵机（Pitch Servo，普通位置舵机用法）。
 *       和舵机对准用的是同一个舵机，所以舵机对准打开时自动俯仰暂停。</li>
 *   <li><b>出球口偏移补偿</b>：出球口和摄像头不在一个点时，"对准"不是标签在画面正中，而是偏一点点
 *       （{@link #getDesiredBearingDegrees()}，由 {@code AIM_EXIT_LEFT_OF_CAMERA_CM} 和距离算出），
 *       PID 和 {@link #isAligned()} 都按这个算。</li>
 *   <li><b>发射就绪判据</b>：综合判断目标可见、角度对准、俯仰到位、飞轮转速达标。</li>
 *   <li><b>看不到目标时</b>（见 {@link AimFallbackPolicy}）：有预瞄来源（{@link #setPreAimBearingSource}）就按预瞄方位角转；
 *       否则目标刚从视野边缘跑出去时，往它最后出现的那一侧继续慢慢转；都没有就不转。看到目标后立刻交还给视觉。</li>
 *   <li><b>摄像头延迟补偿</b>（见 {@link CameraLatencyCompensator}）：画面是 {@code CAMERA_LATENCY_MS} 之前拍的，
 *       {@link #getBearingDegrees()} 已经减掉了这段时间里摄像头又转过的角度（转塔按舵机指令估算，底盘用
 *       {@link #setChassisHeadingSource} 给的航向）。画面里的原始值见 {@link #getRawBearingDegrees()}。</li>
 * </ol>
 */
public class AimingSubsystem implements Subsystem, AutoCloseable {
    /** 标识符：瞄准视野内任意可见的 AprilTag */
    public static final int TARGET_ANY_TAG = -1;

    private final AprilTagVision vision;
    private final Servo aimServo;
    private final PID turnPid;

    /** 允许的目标 Tag ID 集合 */
    private final Set<Integer> targetTagIds = new HashSet<>();
    private boolean allowFallbackToAnyTag = false;
    private int activeMatchedTagId = -1;

    /** 非空 = 瞄准这些名字的标签组（篮子口，全大写），而不是单张标签 */
    private final Set<String> targetClusterNames = new HashSet<>();
    private String activeClusterName = "";
    private double activeClusterHeightInches;

    private final boolean ownsVisionInstance;

    // 视觉识别状态
    private List<AprilTagDetection> detections = Collections.emptyList();
    private boolean targetFound;
    private double distanceInches;
    private double bearingDegrees;
    private double yawDegrees;

    // 看不到目标时的依据：预瞄 / 丢失后继续转
    private final AimFallbackPolicy fallback = new AimFallbackPolicy();
    private AimFallbackPolicy.Source aimSource = AimFallbackPolicy.Source.NONE;
    private DoubleSupplier preAimBearingSource;
    private double preAimBearingDegrees = Double.NaN;

    // 控制输出与控制状态
    private double turnPower;
    private double pitchPosition;
    private boolean autoPitchEnabled;

    // 舵机对准
    /** 单圈 dt 上限：循环卡顿后的第一圈不会让积分和舵机一下子跳很远。 */
    private static final double MAX_DT_SECONDS = 0.1;
    private boolean servoAimActive;
    private boolean servoReversed = Constants.AIM_SERVO_REVERSED;
    private double servoAimSpeed = Constants.AIM_SERVO_SPEED;
    private double servoMinOffset = Constants.AIM_SERVO_MIN_OFFSET;
    private double servoStopPos = Constants.AIM_SERVO_STOP_POS;

    private long lastTimeNano;
    private double nowSeconds;

    // 摄像头延迟补偿
    private final CameraLatencyCompensator latency = new CameraLatencyCompensator();
    /** 上一圈 {@link #driveServo} 发给转塔舵机的位置偏移（+ = 向左转）；舵机被当位置舵机用时是 0。 */
    private double commandedTurretOffset;
    /** 按舵机指令累加的转塔角度（度，向左为正）。只用来算短时间内转了多少，漂了没关系。 */
    private double turretTurnDeg;
    /** 实测的转塔转速表（null = 用 TURRET_DEG_PER_SEC_PER_OFFSET 线性估算）。 */
    private TurretSpeedTable turretSpeedTable;
    private DoubleSupplier chassisHeadingSource;
    private double lastChassisHeadingDeg = Double.NaN;
    /** 底盘航向展开成连续值（跨过 ±180° 不跳）。 */
    private double chassisTurnDeg;
    private double rawBearingDegrees;

    /**
     * 从 HardwareMap 初始化视觉和舵机。
     *
     * @param hardwareMap FTC 硬件映射
     */
    public AimingSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    /**
     * 传入已有 {@link AprilTagVision} 实例，避免重复创建 VisionPortal 占用相机资源。
     *
     * @param hardwareMap FTC 硬件映射（用于获取舵机）
     * @param existingVision 已存在的视觉实例，为 null 时自动创建
     */
    public AimingSubsystem(HardwareMap hardwareMap, AprilTagVision existingVision) {
        if (existingVision != null) {
            this.vision = existingVision;
            this.ownsVisionInstance = false;
        } else {
            this.vision = new AprilTagVision(hardwareMap);
            this.ownsVisionInstance = true;
        }

        // 尝试加载俯仰角舵机（安全加载：若配置文件无此舵机也不报错崩溃）
        Servo loadedServo;
        try {
            loadedServo = hardwareMap.get(Servo.class, Constants.AIM_SERVO_NAME);
            if (Constants.AIM_SERVO_REVERSED) {
                loadedServo.setDirection(Servo.Direction.REVERSE);
            }
        } catch (Exception e) {
            // 未在 Robot Controller 配置中找到舵机名，允许仅用视觉对准
            loadedServo = null;
        }
        this.aimServo = loadedServo;

        this.turnPid = new PID(Constants.AIM_KP, Constants.AIM_KI, Constants.AIM_KD);
        setTargetTagId(Constants.AIM_TARGET_TAG_ID);
        this.autoPitchEnabled = Constants.AIM_AUTO_PITCH_ENABLED;
        this.pitchPosition = Constants.AIM_SERVO_DEFAULT_POS;
        this.lastTimeNano = System.nanoTime();
        this.turretSpeedTable = TurretSpeedFile.loadIfEnabled();

        if (aimServo != null) {
            aimServo.setPosition(pitchPosition);
        }
    }

    /**
     * 用于单元测试或模拟注入的构造函数。
     */
    public AimingSubsystem(AprilTagVision vision, Servo aimServo, PID turnPid) {
        this.vision = vision;
        this.aimServo = aimServo;
        this.turnPid = turnPid != null ? turnPid : new PID(Constants.AIM_KP, Constants.AIM_KI, Constants.AIM_KD);
        setTargetTagId(Constants.AIM_TARGET_TAG_ID);
        this.autoPitchEnabled = Constants.AIM_AUTO_PITCH_ENABLED;
        this.pitchPosition = Constants.AIM_SERVO_DEFAULT_POS;
        this.ownsVisionInstance = false;
        this.lastTimeNano = System.nanoTime();
    }

    /**
     * 周期性调用的更新逻辑（由 CommandScheduler 每帧自动调用）。
     */
    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = (now - lastTimeNano) / 1_000_000_000.0;
        lastTimeNano = now;
        if (dt <= 0) {
            dt = 0.02; // 兜底 20ms
        } else if (dt > MAX_DT_SECONDS) {
            dt = MAX_DT_SECONDS;
        }

        nowSeconds = now / 1_000_000_000.0;
        updateCameraHeading(dt);
        updateVisionTarget();

        fallback.configureLostHold(Constants.AIM_LOST_SEARCH_ENABLED,
                Constants.AIM_LOST_SEARCH_SECONDS, Constants.AIM_LOST_MIN_BEARING_DEG);
        preAimBearingDegrees = readPreAimBearing();
        AimFallbackPolicy.Source source = fallback.decide(
                targetFound, bearingDegrees, preAimBearingDegrees, now / 1_000_000_000.0);
        if (source != aimSource) {
            // 换了依据：清掉积分和上一次误差，免得微分项在交接那一圈突然跳一下。
            turnPid.reset();
            aimSource = source;
        }
        turnPower = computeTurnPower(source, dt);

        if (servoAimActive) {
            // 舵机对准：连续旋转舵机，PID 输出直接变成转速。每圈都发，没看到目标或已对准时 turnPower 是 0 → 停。
            driveServo(turnPower);
        } else if (targetFound && autoPitchEnabled) {
            setPitchPosition(calculateRecommendedPitch(distanceInches));
        }
    }

    /**
     * 记下这一圈摄像头朝向：转塔按上一圈的舵机指令累加（这一圈 dt 里舵机就是按那个指令在转），
     * 底盘用航向来源（有的话）。
     */
    private void updateCameraHeading(double dt) {
        turretTurnDeg += TurretSpeedTable.degPerSec(turretSpeedTable, commandedTurretOffset,
                Constants.TURRET_DEG_PER_SEC_PER_OFFSET, Constants.TURRET_DEADBAND_OFFSET) * dt;

        if (chassisHeadingSource != null) {
            double heading = chassisHeadingSource.getAsDouble();
            if (!Double.isNaN(heading) && !Double.isInfinite(heading)) {
                if (!Double.isNaN(lastChassisHeadingDeg)) {
                    chassisTurnDeg += MathUtils.normalizeAngle(heading - lastChassisHeadingDeg);
                }
                lastChassisHeadingDeg = heading;
            }
        }
        latency.recordHeading(nowSeconds, turretTurnDeg + chassisTurnDeg);
    }

    /** 把选中目标的原始 bearing 按拍照到现在摄像头转过的角度修正。 */
    private double compensatedBearing(AprilTagDetection detection) {
        rawBearingDegrees = detection.ftcPose.bearing;
        if (!Constants.AIM_LATENCY_COMP_ENABLED) {
            latency.clearFrame();
            return rawBearingDegrees;
        }
        long frameId = detection.frameAcquisitionNanoTime;
        if (frameId == 0L) {
            frameId = System.nanoTime();   // SDK 没给帧时间：每圈都当新帧，至少按固定延迟补
        }
        latency.onFrame(frameId, nowSeconds, Constants.CAMERA_LATENCY_MS / 1000.0);
        return latency.compensate(rawBearingDegrees);
    }

    /** 按这一圈的依据算转向输出 [-1, 1]（正 = 向左）。已对准或没有依据时返回 0 并清 PID。 */
    private double computeTurnPower(AimFallbackPolicy.Source source, double dt) {
        switch (source) {
            case VISION:
                if (!isAligned()) {
                    // FTC bearing 和底盘的 turn 都以向左为正。误差 = 摄像头里的偏角 - 出球口补偿后该有的偏角。
                    return turnPid.update(getAimErrorDegrees(), 0.0, dt);
                }
                break;
            case PRE_AIM:
                if (Math.abs(preAimBearingDegrees) > Constants.AIM_PREAIM_TOLERANCE_DEG) {
                    double max = Math.abs(Constants.AIM_PREAIM_MAX_POWER);
                    return MathUtils.clamp(turnPid.update(preAimBearingDegrees, 0.0, dt), -max, max);
                }
                break;
            case LOST_HOLD:
                return fallback.holdDirection()
                        * MathUtils.clamp(Constants.AIM_LOST_SEARCH_POWER, 0.0, 1.0);
            default:
                break;
        }
        turnPid.reset();
        return 0.0;
    }

    private double readPreAimBearing() {
        if (preAimBearingSource == null) {
            return Double.NaN;
        }
        double bearing = preAimBearingSource.getAsDouble();
        return Double.isNaN(bearing) || Double.isInfinite(bearing) ? Double.NaN : bearing;
    }

    /**
     * 从视觉系统中查询最新的 AprilTag 识别数据。
     */
    private void updateVisionTarget() {
        if (vision == null) {
            targetFound = false;
            activeMatchedTagId = -1;
            latency.clearFrame();
            return;
        }

        detections = vision.getDetections();
        if (!targetClusterNames.isEmpty()) {
            updateClusterTarget();
            return;
        }
        activeClusterName = "";
        AprilTagDetection bestDetection = null;
        double minAbsBearing = Double.MAX_VALUE;

        // 遍历所有视觉检测结果，筛选指定 Tag ID 且离视野中心偏角最小的目标
        for (AprilTagDetection d : detections) {
            if (d == null || d.ftcPose == null) {
                continue;
            }

            int tagId = -1;
            if (d instanceof AprilTagSingleDetection) {
                tagId = ((AprilTagSingleDetection) d).id;
            }

            boolean isMatch = targetTagIds.isEmpty()
                    || targetTagIds.contains(TARGET_ANY_TAG)
                    || (tagId != -1 && targetTagIds.contains(tagId));

            if (isMatch) {
                double absBearing = Math.abs(d.ftcPose.bearing);
                if (absBearing < minAbsBearing) {
                    minAbsBearing = absBearing;
                    bestDetection = d;
                }
            }
        }

        // 如果未找到指定目标，且开启了降级兜底模式
        if (bestDetection == null && allowFallbackToAnyTag) {
            for (AprilTagDetection d : detections) {
                if (d != null && d.ftcPose != null) {
                    double absBearing = Math.abs(d.ftcPose.bearing);
                    if (absBearing < minAbsBearing) {
                        minAbsBearing = absBearing;
                        bestDetection = d;
                    }
                }
            }
        }

        if (bestDetection != null) {
            AprilTagPoseFtc pose = bestDetection.ftcPose;
            targetFound = true;
            activeMatchedTagId = (bestDetection instanceof AprilTagSingleDetection)
                    ? ((AprilTagSingleDetection) bestDetection).id : -1;
            distanceInches = pose.range;
            bearingDegrees = compensatedBearing(bestDetection);
            yawDegrees = pose.yaw;
        } else {
            targetFound = false;
            activeMatchedTagId = -1;
            distanceInches = 0.0;
            bearingDegrees = 0.0;
            rawBearingDegrees = 0.0;
            yawDegrees = 0.0;
            latency.clearFrame();
        }
    }

    /**
     * 瞄准篮子口：在看到的标签组里，挑名字在 {@link #targetClusterNames} 里、不低于
     * {@code AIM_MIN_BASKET_HEIGHT_INCHES} 的，选最高的。偏角、距离都是标签组原点（篮子口中心）的。
     */
    private void updateClusterTarget() {
        List<AprilTagClusterDetection> clusters = new ArrayList<>();
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagClusterDetection && d.ftcPose != null) {
                clusters.add((AprilTagClusterDetection) d);
            }
        }
        String[] names = new String[clusters.size()];
        double[] heights = new double[clusters.size()];
        for (int i = 0; i < clusters.size(); i++) {
            AprilTagClusterDetection c = clusters.get(i);
            names[i] = c.metadata.name;
            heights[i] = BasketSelector.heightAboveCamera(c.ftcPose.y, c.ftcPose.z, Constants.AIM_CAMERA_PITCH_DEG);
        }

        int best = BasketSelector.pickBest(names, heights, targetClusterNames, Constants.AIM_MIN_BASKET_HEIGHT_INCHES);
        activeMatchedTagId = -1;
        if (best >= 0) {
            AprilTagPoseFtc pose = clusters.get(best).ftcPose;
            targetFound = true;
            activeClusterName = names[best];
            activeClusterHeightInches = heights[best];
            distanceInches = pose.range;
            bearingDegrees = compensatedBearing(clusters.get(best));
            yawDegrees = pose.yaw;
        } else {
            targetFound = false;
            activeClusterName = "";
            activeClusterHeightInches = 0.0;
            distanceInches = 0.0;
            bearingDegrees = 0.0;
            rawBearingDegrees = 0.0;
            yawDegrees = 0.0;
            latency.clearFrame();
        }
    }

    // ==================== 目标设置与状态查询 ====================

    /**
     * 瞄准篮子口（标签组）而不是单张标签。名字不在列表里的标签组不选；看到多个就选更高的。
     * 名字见 {@link BasketSelector#clusterNames}，不分大小写。会取消之前设的单张标签目标。
     */
    public void setTargetClusters(String... names) {
        fallback.forgetTarget();
        targetClusterNames.clear();
        if (names != null) {
            for (String name : names) {
                if (name != null && !name.trim().isEmpty()) {
                    targetClusterNames.add(name.trim().toUpperCase(Locale.ROOT));
                }
            }
        }
        activeClusterName = "";
        activeMatchedTagId = -1;
    }

    /** @return 现在是不是在瞄准篮子口（标签组）而不是单张标签 */
    public boolean isClusterMode() {
        return !targetClusterNames.isEmpty();
    }

    /** @return 当前锁定的标签组名字（比如 "RED SCORING"）；没锁定或不是标签组模式时是空字符串 */
    public String getActiveClusterName() {
        return activeClusterName;
    }

    /** @return 当前锁定的标签组原点比摄像头高多少英寸（已按摄像头仰角修正） */
    public double getActiveClusterHeightInches() {
        return activeClusterHeightInches;
    }

    /** 返回最近一次用于选择目标的画面检测结果。 */
    public List<AprilTagDetection> getDetections() {
        return detections;
    }

    /**
     * 指定单个瞄准的 AprilTag 目标 ID（不启用降级兜底）。
     *
     * @param tagId 目标 Tag ID（如 1, 5, 11）
     */
    public void setTargetTagId(int tagId) {
        setTargetTagId(tagId, false);
    }

    /**
     * 指定单个瞄准的 AprilTag 目标 ID，并可设置当指定 Tag 缺失时是否兜底瞄准任意 Tag。
     *
     * @param tagId 目标 Tag ID
     * @param allowFallback true 表示找不到指定 Tag 时允许对准视野内任意可见 Tag
     */
    public void setTargetTagId(int tagId, boolean allowFallback) {
        fallback.forgetTarget(); // 换目标了，"最后在哪一侧看到"那条记忆作废
        this.targetClusterNames.clear();   // 改瞄单张标签，就不再瞄标签组
        this.targetTagIds.clear();
        this.targetTagIds.add(tagId);
        this.allowFallbackToAnyTag = allowFallback;
    }

    /**
     * 指定一组允许瞄准的 AprilTag 目标 ID（例如红方阵营 Tag `{1, 2, 3}`）。
     * 视野内若有多个匹配 Tag，系统将自动对准离中心偏角最小的那个。
     *
     * @param tagIds 目标 Tag ID 列表
     */
    public void setTargetTagIds(int... tagIds) {
        fallback.forgetTarget();
        this.targetClusterNames.clear();
        this.targetTagIds.clear();
        if (tagIds != null) {
            for (int id : tagIds) {
                this.targetTagIds.add(id);
            }
        }
        this.allowFallbackToAnyTag = false;
    }

    /**
     * 设置为瞄准视野内任意可见的 AprilTag。
     */
    public void setTargetAnyTag() {
        setTargetTagId(TARGET_ANY_TAG, false);
    }

    /** @return 当前设定的主目标 Tag ID（为 TARGET_ANY_TAG 时表示对准任意 Tag） */
    public int getTargetTagId() {
        if (targetTagIds.isEmpty()) {
            return TARGET_ANY_TAG;
        }
        return targetTagIds.iterator().next();
    }

    /** @return 当前实际锁定到的 Tag ID（未锁定任何目标时返回 -1） */
    public int getActiveMatchedTagId() {
        return activeMatchedTagId;
    }

    /** @return 是否捕获到符合条件的瞄准目标 */
    public boolean hasTarget() {
        return targetFound;
    }

    /**
     * 设置预瞄来源：看不到标签时，按它给的偏角（度，<b>向左为正</b>，和 bearing 一致）去转，
     * 摄像头一看到标签就交还给视觉。返回 NaN 表示"现在算不出来"，此时预瞄不起作用；传 null 关闭预瞄。
     * 偏角怎么从里程计算出来见 {@link org.firstinspires.ftc.teamcode.utils.GoalBearing}。
     *
     * <p>注意这个偏角必须是"摄像头现在朝向"到球门的角度。舵机转塔不动底盘，所以要把转塔相对车头转过的角度减掉，
     * 不知道转塔角度就返回 NaN。
     */
    public void setPreAimBearingSource(DoubleSupplier source) {
        this.preAimBearingSource = source;
        this.preAimBearingDegrees = Double.NaN;
    }

    /** @return 这一圈转向的依据：视觉 / 预瞄 / 丢失后继续转 / 无 */
    public AimFallbackPolicy.Source getAimSource() {
        return aimSource;
    }

    /** @return 最近一圈预瞄偏角（度，向左为正）；没设预瞄来源或算不出来时是 NaN */
    public double getPreAimBearingDegrees() {
        return preAimBearingDegrees;
    }

    /** @return 相对目标的直线距离（英寸），无目标时返回 0 */
    public double getDistanceInches() {
        return distanceInches;
    }

    /**
     * @return 相对目标的偏角（度，正表示目标在视野左侧，负表示在右侧，和 FTC 的 bearing 一致），无目标时返回 0。
     *         已做摄像头延迟补偿：是"摄像头现在朝向"到目标的偏角，不是拍照那一刻的。
     */
    public double getBearingDegrees() {
        return bearingDegrees;
    }

    /** @return 画面里的原始偏角（度，向左为正，没做延迟补偿），无目标时返回 0 */
    public double getRawBearingDegrees() {
        return rawBearingDegrees;
    }

    /** @return 延迟补偿减掉了多少度（= 原始偏角 - 补偿后偏角），无目标或关了补偿时返回 0 */
    public double getLatencyCorrectionDegrees() {
        return targetFound ? rawBearingDegrees - bearingDegrees : 0.0;
    }

    /**
     * 底盘航向来源（度，<b>逆时针 / 向左为正</b>，比如 {@code odo::getHeadingDegrees}），用于延迟补偿里
     * "拍照后底盘又转了多少"。返回 NaN 表示这一圈不知道。传 null 关闭（只补转塔）。
     * 摄像头装在底盘上、靠转底盘对准（{@code AimCommand}）时一定要给，否则底盘转动不会被补偿。
     */
    public void setChassisHeadingSource(DoubleSupplier source) {
        this.chassisHeadingSource = source;
        this.lastChassisHeadingDeg = Double.NaN;
    }

    /**
     * 出球口和摄像头不在一个点（{@code AIM_EXIT_LEFT_OF_CAMERA_CM}），对准后标签在摄像头画面里该有的偏角
     * （度，向左为正）。距离越近偏得越多。没有目标时返回 0。
     */
    public double getDesiredBearingDegrees() {
        if (!targetFound) {
            return 0.0;
        }
        return GoalBearing.exitOffsetDegrees(Constants.AIM_EXIT_LEFT_OF_CAMERA_CM / 2.54, distanceInches)
                - Constants.AIM_CAMERA_YAW_DEG;   // 摄像头往左偏 → 对准时目标在画面右边（偏角为负）
    }

    /**
     * 手动把出球口对准目标时调用：按现在看到的偏角反推 {@code AIM_CAMERA_YAW_DEG} 该填多少（度，摄像头往左偏为正）。
     * 没有目标时返回 NaN。
     */
    public double getMeasuredCameraYawDegrees() {
        if (!targetFound) {
            return Double.NaN;
        }
        return GoalBearing.exitOffsetDegrees(Constants.AIM_EXIT_LEFT_OF_CAMERA_CM / 2.54, distanceInches)
                - bearingDegrees;
    }

    /** @return 离"该有的偏角"还差多少（度，向左为正）：摄像头里的偏角 - 补偿后该有的偏角。PID 要把它压到 0。 */
    public double getAimErrorDegrees() {
        return targetFound ? bearingDegrees - getDesiredBearingDegrees() : 0.0;
    }

    /** @return 目标的 Yaw 偏转角（度） */
    public double getYawDegrees() {
        return yawDegrees;
    }

    /**
     * 获取 PID 自动转向所需的底盘旋转功率 [-1.0, 1.0]。
     * <p>结合 Mecanum 底盘：+turnPower 为逆时针旋转，-turnPower 为顺时针旋转。
     */
    public double getTurnPower() {
        return turnPower;
    }

    /**
     * 底盘航向是否已精确对准目标（偏角在容差范围内）。
     */
    public boolean isAligned() {
        return targetFound && Math.abs(getAimErrorDegrees()) <= Constants.AIM_HEADING_TOLERANCE_DEG;
    }

    // ==================== 舵机对准（不动底盘） ====================

    /**
     * 打开 / 关闭舵机对准。打开后每次 {@link #periodic()} 都按 PID 输出驱动舵机转；
     * 关掉的那一刻舵机会先停下（之后可以用 {@link #driveServo(double)} 手动转）。
     * 每次打开都会清掉 PID 的积分和上一次误差。
     */
    public void setServoAimActive(boolean active) {
        if (active && !servoAimActive) {
            turnPid.reset();
        }
        if (!active && servoAimActive) {
            stopServo();
        }
        servoAimActive = active;
    }

    /**
     * 让连续旋转舵机按 {@code output}（-1..1）转：0 = 停，正 / 负 = 往两个方向转，绝对值越大转得越快。
     * 位置 = 停止位置 ± max(|output| × 速度, 起转偏移)。舵机对准和手动转用的是同一个映射。
     */
    public void driveServo(double output) {
        double out = MathUtils.clamp(output, -1.0, 1.0);
        double offset = 0.0;
        if (out != 0.0) {
            offset = Math.copySign(Math.max(Math.abs(out) * servoAimSpeed, servoMinOffset), out);
        }
        applyServoPosition(servoStopPos + offset);
        commandedTurretOffset = pitchPosition - servoStopPos;   // 限位后的实际偏移，延迟补偿按它估算转塔转了多少
    }

    /** 换转塔转速表（null = 用线性系数），比如测完新表后不重开程序就生效。 */
    public void setTurretSpeedTable(TurretSpeedTable table) {
        this.turretSpeedTable = table;
    }

    /** @return 正在用的转塔转速表；null = 用线性系数。 */
    public TurretSpeedTable getTurretSpeedTable() {
        return turretSpeedTable;
    }

    /**
     * 直接按位置偏移转（位置 = 停止位置 + offset，正 = 向左），不乘 {@code AIM_SERVO_SPEED}。
     * 比如转塔绕行时要满速（offset 0.5 → 位置 1.0 / 0.0）。延迟补偿照样按它算转塔转了多少。
     */
    public void driveServoOffset(double offset) {
        applyServoPosition(servoStopPos + offset);
        commandedTurretOffset = pitchPosition - servoStopPos;
    }

    /** 让舵机停下（发停止位置）。OpMode 结束前一定要调，免得连续旋转舵机一直转。 */
    public void stopServo() {
        setPitchPosition(servoStopPos);
    }

    public boolean isServoAimActive() {
        return servoAimActive;
    }

    /** 配置里有没有找到瞄准舵机。没找到时所有舵机操作都是空操作，只剩视觉数据。 */
    public boolean hasServo() {
        return aimServo != null;
    }

    /**
     * 运行时切换舵机方向。方向反了的症状：开了舵机对准后舵机往远离目标的方向跑，一直冲到头。
     * 注意舵机位置会跟着镜像：同一个位置数字，换方向后实际转到另一侧（位置 p 对应实际 1-p）。
     */
    public void setServoReversed(boolean reversed) {
        servoReversed = reversed;
        turnPid.reset();
        if (aimServo != null) {
            aimServo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            aimServo.setPosition(pitchPosition);
        }
    }

    public boolean isServoReversed() {
        return servoReversed;
    }

    /** 运行时改瞄准 PID（底盘瞄准和舵机瞄准用的是同一组），同时清掉积分。 */
    public void setAimPid(double kP, double kI, double kD) {
        turnPid.setCoefficients(kP, kI, kD);
        turnPid.reset();
    }

    /** 舵机对准：PID 输出为 1.0 时，舵机位置离停止位置多远（越大转得越快，0.5 是满速）。 */
    public void setServoAimSpeed(double offsetAtFullOutput) {
        this.servoAimSpeed = offsetAtFullOutput;
    }

    public double getServoAimSpeed() {
        return servoAimSpeed;
    }

    /** 起转偏移：只要输出不是 0，舵机位置至少离停止位置这么远。连续旋转舵机在中点附近有死区，太小不会转。 */
    public void setServoMinOffset(double minOffset) {
        this.servoMinOffset = minOffset;
    }

    public double getServoMinOffset() {
        return servoMinOffset;
    }

    /** 停止位置：舵机不转时发的位置，一般 0.5；舵机在 0.5 时还在慢慢爬就微调它。 */
    public void setServoStopPos(double stopPos) {
        this.servoStopPos = stopPos;
    }

    public double getServoStopPos() {
        return servoStopPos;
    }

    /** 直接设舵机位置（和 {@link #setPitchPosition(double)} 是同一个舵机、同一个限位）。 */
    public void setServoPosition(double position) {
        setPitchPosition(position);
    }

    public double getServoPosition() {
        return pitchPosition;
    }

    // ==================== 俯仰角舵机与计算推导 ====================

    /**
     * 手动设置俯仰角舵机位置。
     *
     * @param position 舵机位置 [0.0, 1.0]
     */
    public void setPitchPosition(double position) {
        applyServoPosition(position);
        commandedTurretOffset = 0.0;   // 当位置舵机用：不是转速，延迟补偿不按它累加转塔角度
    }

    private void applyServoPosition(double position) {
        this.pitchPosition = MathUtils.clamp(position, Constants.AIM_SERVO_MIN_POS, Constants.AIM_SERVO_MAX_POS);
        if (aimServo != null) {
            aimServo.setPosition(this.pitchPosition);
        }
    }

    /** @return 当前俯仰舵机目标位置 */
    public double getPitchPosition() {
        return pitchPosition;
    }

    /**
     * 设置是否开启随距离自动调整俯仰角。
     */
    public void setAutoPitchEnabled(boolean enabled) {
        this.autoPitchEnabled = enabled;
    }

    /** @return 是否开启了自动俯仰角调整 */
    public boolean isAutoPitchEnabled() {
        return autoPitchEnabled;
    }

    /**
     * 根据当前测量距离推算推荐的发射飞轮转速 (RPM)。
     *
     * @param distance Inches 距离
     * @return 推荐 RPM
     */
    public double calculateRecommendedRpm(double distance) {
        if (distance <= 0) {
            return Constants.AIM_BASE_RPM;
        }
        return Constants.AIM_BASE_RPM + (distance * Constants.AIM_RPM_PER_INCH);
    }

    /**
     * 根据当前测量距离推算推荐的俯仰舵机位置。
     *
     * @param distance Inches 距离
     * @return 推荐舵机位置 [0.0, 1.0]
     */
    public double calculateRecommendedPitch(double distance) {
        if (distance <= 0) {
            return Constants.AIM_SERVO_DEFAULT_POS;
        }
        double targetPos = Constants.AIM_PITCH_BASE_POS + (distance * Constants.AIM_PITCH_PER_INCH);
        return MathUtils.clamp(targetPos, Constants.AIM_SERVO_MIN_POS, Constants.AIM_SERVO_MAX_POS);
    }

    // ==================== 复合状态检查 ====================

    /**
     * 检查机器人的发射系统是否已完全就绪（可以击发）。
     *
     * @param shooter 搭配使用的 ShooterSubsystem，若为 null 则仅检查对准状态
     * @return true 表示目标锁定、偏角对准且飞轮转速到位
     */
    public boolean isReadyToShoot(ShooterSubsystem shooter) {
        if (!hasTarget() || !isAligned()) {
            return false;
        }
        if (shooter != null) {
            return shooter.isReady();
        }
        return true;
    }

    /** @return 获取绑定的 AprilTagVision 接口 */
    public AprilTagVision getVision() {
        return vision;
    }

    /** 重置转向 PID 控制器 */
    public void resetPid() {
        turnPid.reset();
    }

    @Override
    public void close() {
        if (ownsVisionInstance && vision != null) {
            vision.close();
        }
    }
}
