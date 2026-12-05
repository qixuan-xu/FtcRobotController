package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.control.PID;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * 自动瞄准与视觉对准子系统 (AimingSubsystem)。
 *
 * <p>核心功能：
 * <ol>
 *   <li><b>视觉目标追踪</b>：基于 {@link AprilTagVision} 识别指定 ID（或一组 ID / 任意 Tag）的 AprilTag 目标。</li>
 *   <li><b>底盘自动对准</b>：使用 PID 控制器根据目标的 bearing（角度偏角）计算转向功率，使底盘旋转对准目标中心。</li>
 *   <li><b>自动俯仰控制</b>：结合距离（range）自动调节发射俯仰角舵机（Pitch Servo）。</li>
 *   <li><b>发射就绪判据</b>：综合判断目标可见、角度对准、俯仰到位、飞轮转速达标。</li>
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

    private final boolean ownsVisionInstance;

    // 视觉识别状态
    private List<AprilTagDetection> detections = Collections.emptyList();
    private boolean targetFound;
    private double distanceInches;
    private double bearingDegrees;
    private double yawDegrees;

    // 控制输出与控制状态
    private double turnPower;
    private double pitchPosition;
    private boolean autoPitchEnabled;

    private long lastTimeNano;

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
        }

        updateVisionTarget();

        if (targetFound && !isAligned()) {
            // FTC bearing 和底盘的 turn 都以向左为正。
            turnPower = turnPid.update(bearingDegrees, 0.0, dt);
        } else {
            turnPid.reset();
            turnPower = 0.0;
        }

        if (targetFound && autoPitchEnabled) {
            setPitchPosition(calculateRecommendedPitch(distanceInches));
        }
    }

    /**
     * 从视觉系统中查询最新的 AprilTag 识别数据。
     */
    private void updateVisionTarget() {
        if (vision == null) {
            targetFound = false;
            activeMatchedTagId = -1;
            return;
        }

        detections = vision.getDetections();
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
            bearingDegrees = pose.bearing;
            yawDegrees = pose.yaw;
        } else {
            targetFound = false;
            activeMatchedTagId = -1;
            distanceInches = 0.0;
            bearingDegrees = 0.0;
            yawDegrees = 0.0;
        }
    }

    // ==================== 目标设置与状态查询 ====================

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

    /** @return 相对目标的直线距离（英寸），无目标时返回 0 */
    public double getDistanceInches() {
        return distanceInches;
    }

    /** @return 相对目标的偏角（度，正表示目标在视野右侧，负表示在左侧），无目标时返回 0 */
    public double getBearingDegrees() {
        return bearingDegrees;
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
        return targetFound && Math.abs(bearingDegrees) <= Constants.AIM_HEADING_TOLERANCE_DEG;
    }

    // ==================== 俯仰角舵机与计算推导 ====================

    /**
     * 手动设置俯仰角舵机位置。
     *
     * @param position 舵机位置 [0.0, 1.0]
     */
    public void setPitchPosition(double position) {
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
