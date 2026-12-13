package org.firstinspires.ftc.teamcode.subsystem;

/**
 * 舵机转塔的"归零 + 角度估算 + 限位"，只做逻辑，不碰硬件，方便单元测试。
 *
 * <p>转塔用的是<b>连续旋转舵机</b>，没有角度反馈，所以角度只能这样得到：
 * <ol>
 *   <li><b>归零</b>：往微动开关那一侧慢慢转，压到开关就停，此时角度就是已知的 {@link Config#homeAngleDeg}。</li>
 *   <li><b>估算</b>：之后每圈按"发给舵机的位置偏移 × 标定出来的转速 × 时间"累加。会慢慢漂，
 *       但每次转塔再压到开关就会被拉回准确值。</li>
 *   <li><b>限位</b>：压着开关还往里转、或估算角度超出行程，就把输出压成 0，保护线缆和开关。</li>
 * </ol>
 *
 * <p>角度和输出的符号：<b>向左为正</b>（和 AprilTag 的 bearing、{@code AimingSubsystem.getTurnPower()} 一致），
 * 0 度 = 转塔正对车头前方。输出 +1 = 向左转，-1 = 向右转。
 */
public final class TurretTracker {
    /** 参数，调用方每圈从 Constants 抄一遍就能在 Dashboard 里实时改。 */
    public static final class Config {
        /** 压着开关时转塔相对车头的角度（度，向左为正）。 */
        public double homeAngleDeg = -90.0;
        /** 往哪边转会碰到开关：+1 向左，-1 向右。 */
        public int homeDirection = -1;
        /** 从开关位置往另一端最多能转多远（度，量出来）。 */
        public double rangeDeg = 180.0;
        /** 舵机位置每偏离停止位置 1.0，转塔每秒转多少度（用校准得到）。 */
        public double degPerSecPerOffset = 500.0;
        /** 位置偏移小于这个，舵机不转（死区），估算时当 0。 */
        public double deadbandOffset = 0.02;
        /** 归零时的输出大小 [0, 1]。 */
        public double homingOutput = 0.4;
        /** 归零最多转多久，超时算失败。 */
        public double homingTimeoutSeconds = 8.0;
        /** 归零后是否按估算角度做软限位。 */
        public boolean softLimitEnabled = true;
    }

    public final Config config = new Config();

    private boolean homed;
    private boolean homing;
    private boolean homingFailed;
    private double homingStartSeconds;
    private double angleDeg = Double.NaN;

    /** 开始归零。归零期间角度未知（{@link #isHomed()} 为 false）。 */
    public void startHoming(double nowSeconds) {
        homing = true;
        homingFailed = false;
        homed = false;
        angleDeg = Double.NaN;
        homingStartSeconds = nowSeconds;
    }

    /** 中止归零（不改变已有角度状态以外的东西）。 */
    public void cancelHoming() {
        homing = false;
    }

    /**
     * 归零时该发的输出。压到开关就完成并返回 0；超时就失败并返回 0；不在归零中返回 NaN。
     * 开关一开始就是压着的，会立刻完成。
     */
    public double homingOutput(boolean switchPressed, double nowSeconds) {
        if (!homing) {
            return Double.NaN;
        }
        if (switchPressed) {
            finishHoming();
            return 0.0;
        }
        if (nowSeconds - homingStartSeconds > config.homingTimeoutSeconds) {
            homing = false;
            homingFailed = true;
            return 0.0;
        }
        return config.homeDirection * Math.abs(config.homingOutput);
    }

    /** 忘掉原点：角度重新变成未知，直到下次归零或压到开关。 */
    public void clearHome() {
        homing = false;
        homingFailed = false;
        homed = false;
        angleDeg = Double.NaN;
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
        double offset = Math.abs(commandedOffset) < config.deadbandOffset ? 0.0 : commandedOffset;
        angleDeg += config.degPerSecPerOffset * offset * dtSeconds;
    }

    /**
     * 限位：返回允许发出的输出（+ = 向左）。压着开关还往开关那边转、或估算角度已到行程尽头还往外转，都返回 0。
     * 归零中的输出不要经过这里（归零本来就是往开关转）。
     */
    public double limitOutput(double output, boolean switchPressed) {
        if (output == 0.0 || Double.isNaN(output)) {
            return 0.0;
        }
        int direction = output > 0.0 ? 1 : -1;
        if (switchPressed && direction == config.homeDirection) {
            return 0.0;
        }
        if (homed && config.softLimitEnabled) {
            if (direction > 0 && angleDeg >= maxAngleDeg()) {
                return 0.0;
            }
            if (direction < 0 && angleDeg <= minAngleDeg()) {
                return 0.0;
            }
        }
        return output;
    }

    /** 行程里角度最小的一端（度）。 */
    public double minAngleDeg() {
        return Math.min(config.homeAngleDeg, farEndAngleDeg());
    }

    /** 行程里角度最大的一端（度）。 */
    public double maxAngleDeg() {
        return Math.max(config.homeAngleDeg, farEndAngleDeg());
    }

    /** 开关对面那一端的角度（度）。 */
    public double farEndAngleDeg() {
        return config.homeAngleDeg - config.homeDirection * config.rangeDeg;
    }

    public boolean isHomed() {
        return homed;
    }

    public boolean isHoming() {
        return homing;
    }

    public boolean hasHomingFailed() {
        return homingFailed;
    }

    /** @return 估算的转塔角度（度，向左为正）；还没归零时是 NaN。 */
    public double getAngleDeg() {
        return homed ? angleDeg : Double.NaN;
    }

    /**
     * 标定转速：转塔从开关出发，以固定的位置偏移转到另一端的机械尽头，用了 {@code seconds} 秒。
     *
     * @param travelDeg 走过的角度（度），一般就是 {@link Config#rangeDeg}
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
