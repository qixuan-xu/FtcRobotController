package org.firstinspires.ftc.teamcode.subsystem;

import java.util.Arrays;

/**
 * 测转塔转速表的流程（只做逻辑，不碰硬件，方便单元测试）。
 *
 * <p>前提：转塔上的线拔掉了，可以一直整圈转。微动开关每圈被压一次，所以<b>相邻两次压下之间正好是 360°</b>，
 * 不用估算、不用量角器。每一档：
 * <ol>
 *   <li>以这档偏移转起来，等 {@link Settings#spinUpSeconds} 让速度稳定；</li>
 *   <li>等第一次压到开关，开始计时；</li>
 *   <li>数整圈：转够 {@link Settings#maxRevolutions} 圈，或者至少 1 圈且已经测了 {@link Settings#minMeasureSeconds} 秒，
 *       转速 = 360 × 圈数 / 用时；</li>
 *   <li>{@link Settings#stepTimeoutSeconds} 内一直没压到开关，就记 0（在死区里不转）；压到以后再给
 *       {@link Settings#stepTimeoutSeconds} 数圈，这段时间一圈都没转完也记 0。两段分开算，慢档开始时离开关远也不会被误记成 0。</li>
 * </ol>
 * 先测向左、再测向右；每个方向从快到慢测，某档记了 0，更慢的几档肯定也不转，直接记 0 跳过。
 *
 * <p>省时间：一档测完时转塔正好压在开关上（是数到一圈才结束的），同方向的下一档就直接从这次压下开始数，
 * 不再转起来、等下一次压开关——慢档一圈要几十秒，这样每档能省将近一圈。换速度的那一下（零点几秒）算进了第一圈，
 * 慢档一圈几十秒，影响很小（{@link Settings#chainSteps} 关掉就每档都重新转起来再等开关）。
 */
public final class TurretSpeedCalibrator {
    /** 流程参数。 */
    public static final class Settings {
        /** 换档后先转多久再开始找开关（秒）。 */
        public double spinUpSeconds = 0.5;
        /** 换方向前先停多久（秒）。 */
        public double pauseSeconds = 0.5;
        /** 每档最多测几圈。 */
        public int maxRevolutions = 3;
        /** 转完 1 圈以后，测满这么久就够了（秒），慢档不用等 3 圈。 */
        public double minMeasureSeconds = 6.0;
        /**
         * 等第一次压到开关、以及压到后数完一圈，各自最多等这么久，超了记 0（秒）。
         * 要比最慢那档转一圈还长（Axon MAX + 5:1，偏移 0.03 一圈大概 60 秒）。
         */
        public double stepTimeoutSeconds = 90.0;
        /** 同方向换档时，直接从上一档结束的那次压开关开始数，省掉等开关的时间。 */
        public boolean chainSteps = true;
        /** 两次压下至少隔这么久才算新的一圈（秒），防开关抖动。 */
        public double minEdgeGapSeconds = 0.25;
    }

    /** 走到哪一步了。 */
    public enum Phase {
        IDLE, PAUSE, SPIN_UP, WAIT_FIRST_EDGE, MEASURE, DONE, ABORTED
    }

    public final Settings settings = new Settings();

    private final double[] offsets;       // 从快到慢（从大到小）
    private final double[] leftDegPerSec;
    private final double[] rightDegPerSec;

    private Phase phase = Phase.IDLE;
    private int step;                     // 0..n-1 向左，n..2n-1 向右
    private double phaseStartSeconds;
    private double firstEdgeSeconds;
    private double lastEdgeSeconds;
    private int revolutions;
    private boolean lastPressed = true;   // 一开始当它是压着的：开机就压着不算"压下"
    private String lastResult = "";

    /** @param offsets 要测的偏移（正数，顺序随意） */
    public TurretSpeedCalibrator(double... offsets) {
        double[] sorted = new double[offsets.length];
        for (int i = 0; i < offsets.length; i++) {
            sorted[i] = Math.abs(offsets[i]);
        }
        Arrays.sort(sorted);
        this.offsets = new double[sorted.length];
        for (int i = 0; i < sorted.length; i++) {
            this.offsets[i] = sorted[sorted.length - 1 - i];
        }
        this.leftDegPerSec = new double[offsets.length];
        this.rightDegPerSec = new double[offsets.length];
        clearResults();
    }

    private void clearResults() {
        Arrays.fill(leftDegPerSec, Double.NaN);
        Arrays.fill(rightDegPerSec, Double.NaN);
    }

    /** 从头开始测。 */
    public void start(double nowSeconds) {
        clearResults();
        step = 0;
        lastResult = "";
        lastPressed = true;
        enter(offsets.length == 0 ? Phase.DONE : Phase.SPIN_UP, nowSeconds);
    }

    /** 中止（舵机要发停）。 */
    public void abort() {
        if (isRunning()) {
            phase = Phase.ABORTED;
        }
    }

    private void enter(Phase next, double nowSeconds) {
        phase = next;
        phaseStartSeconds = nowSeconds;
    }

    /**
     * 每圈调一次。
     *
     * @return 这一圈该发给舵机的位置偏移（带符号，正 = 向左）；不在测（没开始 / 测完 / 中止 / 换方向停顿）时是 0
     */
    public double update(boolean switchPressed, double nowSeconds) {
        boolean pressedNow = switchPressed && !lastPressed;
        lastPressed = switchPressed;
        double elapsed = nowSeconds - phaseStartSeconds;
        switch (phase) {
            case PAUSE:
                if (elapsed >= settings.pauseSeconds) {
                    enter(Phase.SPIN_UP, nowSeconds);
                    return currentOffset();
                }
                return 0.0;
            case SPIN_UP:
                if (elapsed >= settings.spinUpSeconds) {
                    enter(Phase.WAIT_FIRST_EDGE, nowSeconds);
                }
                return currentOffset();
            case WAIT_FIRST_EDGE:
                if (pressedNow) {
                    firstEdgeSeconds = nowSeconds;
                    lastEdgeSeconds = nowSeconds;
                    revolutions = 0;
                    enter(Phase.MEASURE, nowSeconds);   // 数圈的超时从压到开关重新算
                } else if (elapsed > settings.stepTimeoutSeconds) {
                    return record(0.0, nowSeconds, false);
                }
                return currentOffset();
            case MEASURE:
                if (pressedNow && nowSeconds - lastEdgeSeconds >= settings.minEdgeGapSeconds) {
                    revolutions++;
                    lastEdgeSeconds = nowSeconds;
                    double measured = nowSeconds - firstEdgeSeconds;
                    if (revolutions >= settings.maxRevolutions || measured >= settings.minMeasureSeconds) {
                        return record(360.0 * revolutions / measured, nowSeconds, true);
                    }
                } else if (elapsed > settings.stepTimeoutSeconds) {
                    double speed = revolutions > 0
                            ? 360.0 * revolutions / (lastEdgeSeconds - firstEdgeSeconds) : 0.0;
                    return record(speed, nowSeconds, false);
                }
                return currentOffset();
            default:
                return 0.0;
        }
    }

    /**
     * 记下这一档，进下一档；返回下一档这一圈该发的偏移。
     *
     * @param onSwitch 这一刻转塔正好压下开关（数完圈结束的），同方向的下一档可以直接从这里开始数
     */
    private double record(double degPerSec, double nowSeconds, boolean onSwitch) {
        int n = offsets.length;
        boolean left = step < n;
        int index = left ? step : step - n;
        (left ? leftDegPerSec : rightDegPerSec)[index] = degPerSec;
        lastResult = String.format(java.util.Locale.US, "%s 偏移 %.3f → %.1f 度/秒",
                left ? "向左" : "向右", offsets[index], degPerSec);

        if (degPerSec == 0.0) {
            // 这档都不转，更慢的也不会转：这个方向剩下的都记 0。
            double[] speeds = left ? leftDegPerSec : rightDegPerSec;
            for (int i = index + 1; i < n; i++) {
                speeds[i] = 0.0;
            }
            step = left ? n : 2 * n;
        } else {
            step++;
        }

        if (step >= 2 * n) {
            enter(Phase.DONE, nowSeconds);
            return 0.0;
        }
        if (left && step >= n) {
            enter(Phase.PAUSE, nowSeconds);   // 换方向：先停一下
            return 0.0;
        }
        if (onSwitch && settings.chainSteps) {
            // 同方向、正压着开关：直接从这次压下开始数下一档
            firstEdgeSeconds = nowSeconds;
            lastEdgeSeconds = nowSeconds;
            revolutions = 0;
            enter(Phase.MEASURE, nowSeconds);
            return currentOffset();
        }
        enter(Phase.SPIN_UP, nowSeconds);
        return currentOffset();
    }

    /** @return 当前这档的位置偏移（带符号，正 = 向左）；不在测或换方向停顿时 0。 */
    public double currentOffset() {
        if (!isRunning() || phase == Phase.PAUSE) {
            return 0.0;
        }
        int n = offsets.length;
        return step < n ? offsets[step] : -offsets[step - n];
    }

    public boolean isRunning() {
        return phase != Phase.IDLE && phase != Phase.DONE && phase != Phase.ABORTED;
    }

    public boolean isDone() {
        return phase == Phase.DONE;
    }

    public Phase getPhase() {
        return phase;
    }

    /** @return 第几档（从 1 开始），一共 {@link #getStepCount()} 档。 */
    public int getStepNumber() {
        return Math.min(step + 1, getStepCount());
    }

    public int getStepCount() {
        return 2 * offsets.length;
    }

    /** @return 这一档已经数到几圈。 */
    public int getRevolutions() {
        return phase == Phase.MEASURE ? revolutions : 0;
    }

    /** @return 这一档已经测了多久（秒），从第一次压到开关算。 */
    public double getMeasuredSeconds(double nowSeconds) {
        return phase == Phase.MEASURE ? nowSeconds - firstEdgeSeconds : 0.0;
    }

    /** @return 现在这一段（等开关 / 数圈）已经多久了（秒），超过 {@link Settings#stepTimeoutSeconds} 记 0。 */
    public double getStepSeconds(double nowSeconds) {
        return phase == Phase.WAIT_FIRST_EDGE || phase == Phase.MEASURE ? nowSeconds - phaseStartSeconds : 0.0;
    }

    public String getLastResult() {
        return lastResult;
    }

    /** @return 测到现在的转速表（没测的档当 0）。 */
    public TurretSpeedTable table() {
        return new TurretSpeedTable(offsets, leftDegPerSec, rightDegPerSec);
    }
}
