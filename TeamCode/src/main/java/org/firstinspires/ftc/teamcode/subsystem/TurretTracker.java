package org.firstinspires.ftc.teamcode.subsystem;

/**
 * 舵机转塔的"归零 + 角度估算 + 限位"，只做逻辑，不碰硬件，方便单元测试。
 *
 * <p>转塔用的是<b>连续旋转舵机</b>，没有角度反馈，所以角度只能这样得到：
 * <ol>
 *   <li><b>归零</b>：微动开关装在行程<b>中间</b>（默认 0°，正对车头），压着开关 = 正好 {@link Config#homeAngleDeg}。
 *       分三步，免得快速转过去停不住、冲过开关：
 *       <ol>
 *         <li><b>快找</b>：以 {@link Config#homingOutput} 先往 {@link Config#homeDirection} 那边找，一段时间没碰到就掉头；
 *             之前归零过（角度大致知道）就直接往开关那边转。</li>
 *         <li><b>停稳</b>：碰到开关先发停，等 {@link Config#homingSettleSeconds}。停稳后还压着开关 → 完成。</li>
 *         <li><b>慢回</b>：冲过头了（开关松开了）→ 以 {@link Config#homingSlowOutput} 往回慢慢转，压到开关再停稳检查一次，
 *             直到停下来时开关是压着的。</li>
 *       </ol></li>
 *   <li><b>估算</b>：之后每圈按"发给舵机的位置偏移对应的转速 × 时间"累加。转速优先查实测的转速表
 *       （{@link Config#speedTable}），没有就用线性系数。会慢慢漂，
 *       但转塔每次扫过开关都会被拉回准确值。</li>
 *   <li><b>限位</b>：归零后估算角度到了左端（开关往左 {@link Config#leftRangeDeg}）或右端
 *       （开关往右 {@link Config#rightRangeDeg}）还往外转，就把输出压成 0，保护线缆。
 *       开关在中间，转塔要从它上面扫过去，所以压着开关<b>不</b>挡任何方向。</li>
 *   <li><b>绕行</b>：行程比一圈还长（默认 450°），同一个朝向可能有两个角度都能到。自动瞄准时目标要是在
 *       限位外面，就用 {@link #planAimOutput} 绕另一边转过去（见那里的说明）。</li>
 * </ol>
 *
 * <p>角度和输出的符号：<b>向左为正</b>（和 AprilTag 的 bearing、{@code AimingSubsystem.getTurnPower()} 一致），
 * 0 度 = 转塔正对车头前方。输出 +1 = 向左转，-1 = 向右转。
 */
public final class TurretTracker {
    /** 参数，调用方每圈从 Constants 抄一遍就能在 Dashboard 里实时改。 */
    public static final class Config {
        /** 压着开关时转塔相对车头的角度（度，向左为正）。开关在正中间就是 0。 */
        public double homeAngleDeg = 0.0;
        /** 归零时先往哪边找开关：+1 向左，-1 向右（没找到会掉头）。 */
        public int homeDirection = -1;
        /** 从开关往左最多能转多少度。 */
        public double leftRangeDeg = 180.0;
        /** 从开关往右最多能转多少度。 */
        public double rightRangeDeg = 270.0;
        /** 舵机位置每偏离停止位置 1.0，转塔每秒转多少度（用校准得到）。有转速表时不用它。 */
        public double degPerSecPerOffset = 500.0;
        /** 实测的转速表（见 {@link TurretSpeedTable}）；null = 用上面的线性系数。 */
        public TurretSpeedTable speedTable;
        /** 位置偏移小于这个，舵机不转（死区），估算时当 0。 */
        public double deadbandOffset = 0.02;
        /** 归零快找时的输出大小 [0, 1]。 */
        public double homingOutput = 0.5;
        /** 冲过开关后慢慢往回转的输出大小 [0, 1]。 */
        public double homingSlowOutput = 0.15;
        /** 碰到开关后先停多久，等转塔停稳再看开关（秒）。 */
        public double homingSettleSeconds = 0.3;
        /** 慢回时最多转多久没碰到开关算失败（秒）。 */
        public double homingSlowTimeoutSeconds = 4.0;
        /**
         * 归零时第一个方向最多转多久；没找到就掉头，再转最多 2 倍这么久，还没找到算失败。
         * 要够转塔从一端走到开关（走 max(左, 右) 那么远）。
         */
        public double homingTimeoutSeconds = 8.0;
        /** 归零后是否按估算角度做软限位。 */
        public boolean softLimitEnabled = true;
        /** 目标在限位外时是否绕另一边转过去。 */
        public boolean unwindEnabled = true;
        /** 目标只超出限位这么多度以内就不绕，停在限位上（免得目标在边界附近来回晃时转塔来回绕）。 */
        public double unwindMarginDeg = 5.0;
        /** 绕行时离目标角度这么多度以内就算到了，交回 PID（摄像头应该又能看到目标了）。 */
        public double unwindArriveDeg = 10.0;
        /** 绕行时离目标还剩这么多度就开始减速（见 {@link TurretTracker#unwindOffset}），免得满速冲过头。 */
        public double unwindSlowdownDeg = 60.0;
    }

    public final Config config = new Config();

    private boolean homed;
    private boolean homing;
    private boolean homingFailed;
    private boolean homingReversed;
    private int homingDirection;
    private double homingLegStartSeconds;
    private HomingPhase homingPhase = HomingPhase.SEARCH;

    /** 归零走到哪一步了。 */
    public enum HomingPhase {
        /** 快速找开关。 */
        SEARCH,
        /** 碰到开关了，停下来等转塔停稳。 */
        SETTLE,
        /** 冲过头了，慢慢往回找开关。 */
        CREEP
    }
    private double angleDeg = Double.NaN;
    private double unwindGoalDeg = Double.NaN;

    /**
     * 开始归零。归零期间角度未知（{@link #isHomed()} 为 false）。
     * 之前已经归零过的话，直接往开关那边转；否则先往 {@link Config#homeDirection} 找。
     */
    public void startHoming(double nowSeconds) {
        int direction = config.homeDirection > 0 ? 1 : -1;
        if (homed && !Double.isNaN(angleDeg) && angleDeg != config.homeAngleDeg) {
            direction = angleDeg > config.homeAngleDeg ? -1 : 1;
        }
        homing = true;
        homingFailed = false;
        homingReversed = false;
        homingDirection = direction;
        homingPhase = HomingPhase.SEARCH;
        homed = false;
        angleDeg = Double.NaN;
        unwindGoalDeg = Double.NaN;
        homingLegStartSeconds = nowSeconds;
    }

    /** 中止归零（不改变已有角度状态以外的东西）。 */
    public void cancelHoming() {
        homing = false;
    }

    /**
     * 归零时该发的输出（+ = 向左）。停下来时开关是压着的才算完成；找不到 / 慢回超时就失败并返回 0；不在归零中返回 NaN。
     * 开关一开始就是压着的，停稳检查一下就完成。
     */
    public double homingOutput(boolean switchPressed, double nowSeconds) {
        if (!homing) {
            return Double.NaN;
        }
        switch (homingPhase) {
            case SETTLE:
                return settleOutput(switchPressed, nowSeconds);
            case CREEP:
                return creepOutput(switchPressed, nowSeconds);
            default:
                return searchOutput(switchPressed, nowSeconds);
        }
    }

    /** 碰到开关：先停下，homingDirection 记着刚才是往哪边转的。 */
    private double startSettle(double nowSeconds) {
        homingPhase = HomingPhase.SETTLE;
        homingLegStartSeconds = nowSeconds;
        return 0.0;
    }

    private double settleOutput(boolean switchPressed, double nowSeconds) {
        if (nowSeconds - homingLegStartSeconds < config.homingSettleSeconds) {
            return 0.0;
        }
        if (switchPressed) {
            finishHoming();
            return 0.0;
        }
        // 停稳了开关却松开了：冲过头了，开关在刚才转的反方向，慢慢回去。
        homingPhase = HomingPhase.CREEP;
        homingDirection = -homingDirection;
        homingLegStartSeconds = nowSeconds;
        return homingDirection * Math.abs(config.homingSlowOutput);
    }

    private double creepOutput(boolean switchPressed, double nowSeconds) {
        if (switchPressed) {
            return startSettle(nowSeconds);
        }
        if (nowSeconds - homingLegStartSeconds > config.homingSlowTimeoutSeconds) {
            failHoming();
            return 0.0;
        }
        return homingDirection * Math.abs(config.homingSlowOutput);
    }

    private void failHoming() {
        homing = false;
        homingFailed = true;
    }

    private double searchOutput(boolean switchPressed, double nowSeconds) {
        if (switchPressed) {
            return startSettle(nowSeconds);
        }
        double elapsed = nowSeconds - homingLegStartSeconds;
        if (!homingReversed && elapsed > config.homingTimeoutSeconds) {
            // 这边没有：掉头往另一边找。要先回到出发点再越过开关，所以给 2 倍时间。
            homingReversed = true;
            homingDirection = -homingDirection;
            homingLegStartSeconds = nowSeconds;
        } else if (homingReversed && elapsed > 2.0 * config.homingTimeoutSeconds) {
            failHoming();
            return 0.0;
        }
        return homingDirection * Math.abs(config.homingOutput);
    }

    /** 忘掉原点：角度重新变成未知，直到下次归零或压到开关。 */
    public void clearHome() {
        homing = false;
        homingFailed = false;
        homed = false;
        angleDeg = Double.NaN;
        unwindGoalDeg = Double.NaN;
    }

    /** 没接开关时：把转塔现在的位置当作原点（角度 = homeAngleDeg）。 */
    public void markHomedHere() {
        finishHoming();
    }

    private void finishHoming() {
        homing = false;
        homingFailed = false;
        homed = true;
        angleDeg = config.homeAngleDeg;
    }

    /**
     * 每圈调一次。压着开关就把角度对回原点；否则按上一圈发给舵机的位置偏移累加角度。
     *
     * @param commandedOffset 上一圈发给舵机的位置 - 停止位置（带符号，正 = 向左转）
     * @param dtSeconds       这一圈的时间
     */
    public void update(double commandedOffset, double dtSeconds, boolean switchPressed) {
        if (switchPressed) {
            // 物理上就在原点：不管之前估成多少，都拉回来。
            homed = true;
            angleDeg = config.homeAngleDeg;
            return;
        }
        if (!homed || dtSeconds <= 0.0) {
            return;
        }
        angleDeg += TurretSpeedTable.degPerSec(config.speedTable, commandedOffset,
                config.degPerSecPerOffset, config.deadbandOffset) * dtSeconds;
    }

    /**
     * 限位：返回允许发出的输出（+ = 向左）。归零后估算角度已到左 / 右尽头还往外转，返回 0。
     * 开关在行程中间，压着它不挡任何方向。归零中的输出不要经过这里。
     */
    public double limitOutput(double output) {
        if (output == 0.0 || Double.isNaN(output)) {
            return 0.0;
        }
        if (homed && config.softLimitEnabled) {
            if (output > 0.0 && angleDeg >= maxAngleDeg()) {
                return 0.0;
            }
            if (output < 0.0 && angleDeg <= minAngleDeg()) {
                return 0.0;
            }
        }
        return output;
    }

    /**
     * 自动瞄准：决定这一圈该按 PID 转，还是绕另一边转过去。返回的输出还要再过 {@link #limitOutput}。
     *
     * <p>目标的角度 = 转塔现在的角度 + 偏角。它在行程里（或超出不到 {@link Config#unwindMarginDeg}）就照常用 PID；
     * 超出了，就看加减 360° 以后能不能落在行程里，能的话以那个角度为目标，用固定输出 {@code unwindOutput} 绕过去。
     * 绕的路上摄像头多半看不到目标，偏角传 NaN 就行，会一直转到离目标 {@link Config#unwindArriveDeg} 以内再交回 PID。
     * 没归零、关了软限位或关了绕行时，直接返回 PID 输出。
     *
     * @param bearingDeg   目标相对转塔现在朝向的偏角（度，向左为正）；现在不知道就传 NaN
     * @param pidOutput    PID 算出来的输出（+ = 向左）
     * @param unwindOutput 绕行时的输出大小 [0, 1]
     */
    public double planAimOutput(double bearingDeg, double pidOutput, double unwindOutput) {
        if (!homed || !config.softLimitEnabled || !config.unwindEnabled) {
            unwindGoalDeg = Double.NaN;
            return pidOutput;
        }
        if (!Double.isNaN(bearingDeg)) {
            double target = angleDeg + bearingDeg;
            // 已经在绕了就不留余量，免得快到时又被余量拉回去。
            double margin = isUnwinding() ? 0.0 : Math.abs(config.unwindMarginDeg);
            boolean direct = target >= minAngleDeg() - margin && target <= maxAngleDeg() + margin;
            double wrapped = wrappedInRange(target);
            if (direct || Double.isNaN(wrapped)) {
                unwindGoalDeg = Double.NaN;
                return pidOutput;
            }
            unwindGoalDeg = wrapped;
        }
        if (!isUnwinding()) {
            return pidOutput;
        }
        double remaining = unwindGoalDeg - angleDeg;
        if (Math.abs(remaining) <= Math.abs(config.unwindArriveDeg)) {
            unwindGoalDeg = Double.NaN;
            return pidOutput;
        }
        return Math.signum(remaining) * Math.abs(unwindOutput);
    }

    /** 把 target 加减整圈后落在行程里、离现在角度最近的那个；一个都没有返回 NaN。不考虑 target 本身。 */
    private double wrappedInRange(double target) {
        double best = Double.NaN;
        for (int turns = -2; turns <= 2; turns++) {
            if (turns == 0) {
                continue;
            }
            double candidate = target + 360.0 * turns;
            if (candidate < minAngleDeg() || candidate > maxAngleDeg()) {
                continue;
            }
            if (Double.isNaN(best) || Math.abs(candidate - angleDeg) < Math.abs(best - angleDeg)) {
                best = candidate;
            }
        }
        return best;
    }

    /**
     * 绕行时该发给舵机的位置偏移（带符号，正 = 向左）：离目标远时用 {@code fullOffset}（比如 0.5 满速），
     * 剩下不到 {@link Config#unwindSlowdownDeg} 时按剩下的角度线性降到 {@code nearOffset}（平时瞄准的最大偏移）。
     * 不在绕时返回 0。
     */
    public double unwindOffset(double fullOffset, double nearOffset) {
        if (!isUnwinding()) {
            return 0.0;
        }
        double remaining = unwindGoalDeg - angleDeg;
        double full = Math.abs(fullOffset);
        double near = Math.min(Math.abs(nearOffset), full);
        double slowdown = Math.abs(config.unwindSlowdownDeg);
        double offset = full;
        if (slowdown > 0.0 && Math.abs(remaining) < slowdown) {
            offset = near + (full - near) * Math.abs(remaining) / slowdown;
        }
        return Math.signum(remaining) * offset;
    }

    /** 正在绕另一边转过去。 */
    public boolean isUnwinding() {
        return !Double.isNaN(unwindGoalDeg);
    }

    /** 不绕了（比如松开自动瞄准）。 */
    public void cancelUnwind() {
        unwindGoalDeg = Double.NaN;
    }

    /** @return 绕行的目标角度（度）；不在绕时是 NaN。 */
    public double getUnwindGoalDeg() {
        return unwindGoalDeg;
    }

    /** 行程右端的角度（度，最小）。 */
    public double minAngleDeg() {
        return config.homeAngleDeg - Math.abs(config.rightRangeDeg);
    }

    /** 行程左端的角度（度，最大）。 */
    public double maxAngleDeg() {
        return config.homeAngleDeg + Math.abs(config.leftRangeDeg);
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isHoming() {
        return homing;
    }

    /** @return 归零走到哪一步（只在 {@link #isHoming()} 时有意义）。 */
    public HomingPhase getHomingPhase() {
        return homingPhase;
    }

    public boolean hasHomingFailed() {
        return homingFailed;
    }

    /** @return 估算的转塔角度（度，向左为正）；还没归零时是 NaN。 */
    public double getAngleDeg() {
        return homed ? angleDeg : Double.NaN;
    }

    /**
     * 标定转速：转塔从开关出发，以固定的位置偏移转到一端的机械尽头，用了 {@code seconds} 秒。
     *
     * @param travelDeg 走过的角度（度），比如往右走到底就是 {@link Config#rightRangeDeg}
     * @param offset    这一路发给舵机的位置偏移大小
     * @return 该填进 {@link Config#degPerSecPerOffset} 的值；输入无效时返回 NaN
     */
    public static double calibrateDegPerSecPerOffset(double travelDeg, double offset, double seconds) {
        double denominator = Math.abs(offset) * seconds;
        if (denominator <= 0.0 || Double.isNaN(denominator)) {
            return Double.NaN;
        }
        return Math.abs(travelDeg) / denominator;
    }
}
