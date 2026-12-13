package org.firstinspires.ftc.teamcode.subsystem;

/**
 * 瞄准时"该听谁的"：摄像头看到目标就听视觉；看不到时，先看有没有预瞄（里程计算出的方位角），
 * 没有的话看目标是不是刚从视野边缘跑出去，是就往它最后消失的那一侧继续转，否则不动。
 *
 * <p>只做决策，不碰硬件、不读 Constants，方便单元测试。偏角一律<b>向左为正</b>（和 FTC 的 AprilTag bearing 一致）。
 */
public final class AimFallbackPolicy {
    /** 当前这一圈的转向依据。 */
    public enum Source {
        /** 摄像头看到了目标：按视觉偏角转。 */
        VISION,
        /** 看不到目标，但有预瞄方位角：按预瞄偏角转。 */
        PRE_AIM,
        /** 看不到目标，但它刚从视野边缘消失：往它最后出现的那一侧继续慢慢转。 */
        LOST_HOLD,
        /** 没有任何依据：不转。 */
        NONE
    }

    private boolean holdEnabled = true;
    private double holdSeconds = 1.5;
    private double holdMinBearingDeg = 10.0;

    private boolean hasSeenTarget;
    private double lastBearingDeg;
    private double lastSeenSeconds;

    /** 设置"丢失后继续转"的参数。每圈调一次也行，Dashboard 里改 Constants 就能实时生效。 */
    public void configureLostHold(boolean enabled, double seconds, double minBearingDeg) {
        this.holdEnabled = enabled;
        this.holdSeconds = seconds;
        this.holdMinBearingDeg = minBearingDeg;
    }

    /**
     * @param targetFound       这一圈视觉有没有看到目标
     * @param bearingDeg        看到时的偏角（向左为正）；没看到时忽略
     * @param preAimBearingDeg  预瞄偏角（向左为正）；没有预瞄或算不出来传 NaN
     * @param nowSeconds        当前时间（秒，单调递增即可）
     */
    public Source decide(boolean targetFound, double bearingDeg, double preAimBearingDeg, double nowSeconds) {
        if (targetFound) {
            hasSeenTarget = true;
            lastBearingDeg = bearingDeg;
            lastSeenSeconds = nowSeconds;
            return Source.VISION;
        }
        if (!Double.isNaN(preAimBearingDeg) && !Double.isInfinite(preAimBearingDeg)) {
            return Source.PRE_AIM;
        }
        if (holdEnabled && hasSeenTarget
                && nowSeconds - lastSeenSeconds <= holdSeconds
                && Math.abs(lastBearingDeg) >= holdMinBearingDeg) {
            return Source.LOST_HOLD;
        }
        return Source.NONE;
    }

    /** 继续转的方向：+1 往左（目标最后在左边），-1 往右。 */
    public double holdDirection() {
        return Math.signum(lastBearingDeg);
    }

    /** 忘掉最后一次看到的目标（比如换了目标 Tag）。 */
    public void forgetTarget() {
        hasSeenTarget = false;
        lastBearingDeg = 0.0;
    }
}
