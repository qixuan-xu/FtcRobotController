package org.firstinspires.ftc.teamcode.subsystem;

import java.util.ArrayDeque;
import java.util.Iterator;

/**
 * 摄像头延迟补偿，只做逻辑，不碰硬件，方便单元测试。
 *
 * <p>摄像头从拍下画面到 AprilTag 结果能读到，中间有一段延迟（{@code CAMERA_LATENCY_MS}）。这段时间里转塔 / 底盘
 * 还在转，所以读到的 bearing 是"拍照那一刻"的，不是"现在"的。不补偿的话 PID 总在追旧数据，转得快时会冲过头来回晃。
 *
 * <p>做法：每圈记一下摄像头朝向（累计角度，度，<b>向左为正</b>）；第一次读到某一帧时，认为它是
 * "现在 - 延迟" 拍的；之后算 bearing 时减掉从拍照到现在摄像头又转了多少：
 * <pre>
 *   现在的 bearing = 画面里的 bearing - (现在朝向 - 拍照时朝向)
 * </pre>
 * 摄像头向左转了，目标在画面里就往右跑，bearing 变小，所以是减。
 */
public final class CameraLatencyCompensator {
    /** 朝向历史保留多久（秒）。比延迟长就行。 */
    private static final double HISTORY_SECONDS = 1.0;

    private final ArrayDeque<double[]> history = new ArrayDeque<>();   // {时间秒, 累计朝向度}

    private long lastFrameId = Long.MIN_VALUE;
    private double frameCaptureSeconds = Double.NaN;

    /** 记下这一圈摄像头的累计朝向（度，向左为正）。时间要单调递增。 */
    public void recordHeading(double nowSeconds, double headingDeg) {
        if (Double.isNaN(nowSeconds) || Double.isNaN(headingDeg)) {
            return;
        }
        history.addLast(new double[]{nowSeconds, headingDeg});
        while (history.size() > 2 && history.peekFirst()[0] < nowSeconds - HISTORY_SECONDS) {
            history.removeFirst();
        }
    }

    /**
     * 告诉它这一圈读到的是哪一帧。第一次见到这一帧时，把它的拍照时间定为 {@code now - latency}；
     * 同一帧连续读到（相机帧率比循环慢）时，拍照时间不变，数据越来越旧，补偿也跟着变大。
     *
     * @param frameId        帧的唯一标识（用 AprilTagDetection.frameAcquisitionNanoTime）
     * @param latencySeconds 拍照到结果可读的延迟（秒）
     */
    public void onFrame(long frameId, double nowSeconds, double latencySeconds) {
        if (frameId != lastFrameId) {
            lastFrameId = frameId;
            frameCaptureSeconds = nowSeconds - Math.max(0.0, latencySeconds);
        }
    }

    /** 忘掉当前帧（比如这一圈没看到目标）。 */
    public void clearFrame() {
        lastFrameId = Long.MIN_VALUE;
        frameCaptureSeconds = Double.NaN;
    }

    /** @return 当前帧的拍照时间（秒）；没有帧时是 NaN */
    public double getFrameCaptureSeconds() {
        return frameCaptureSeconds;
    }

    /**
     * @return 从当前帧拍照到最近一次记录，摄像头转了多少度（向左为正）。没有帧或没有朝向记录时返回 0。
     */
    public double turnSinceCaptureDeg() {
        if (Double.isNaN(frameCaptureSeconds) || history.isEmpty()) {
            return 0.0;
        }
        return history.peekLast()[1] - headingAt(frameCaptureSeconds);
    }

    /** 补偿后的 bearing（度，向左为正）。 */
    public double compensate(double rawBearingDeg) {
        return rawBearingDeg - turnSinceCaptureDeg();
    }

    /** 某个时刻的朝向：两次记录之间线性插值；早于最早记录就用最早的，晚于最新就用最新的。 */
    double headingAt(double tSeconds) {
        double[] first = history.peekFirst();
        if (tSeconds <= first[0]) {
            return first[1];
        }
        double[] prev = first;
        Iterator<double[]> it = history.iterator();
        it.next();
        while (it.hasNext()) {
            double[] next = it.next();
            if (tSeconds <= next[0]) {
                double span = next[0] - prev[0];
                if (span <= 0.0) {
                    return next[1];
                }
                double f = (tSeconds - prev[0]) / span;
                return prev[1] + f * (next[1] - prev[1]);
            }
            prev = next;
        }
        return prev[1];
    }

    /** 清掉所有历史。 */
    public void reset() {
        history.clear();
        clearFrame();
    }
}
