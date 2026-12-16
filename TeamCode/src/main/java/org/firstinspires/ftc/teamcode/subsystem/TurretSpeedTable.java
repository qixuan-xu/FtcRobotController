package org.firstinspires.ftc.teamcode.subsystem;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * 转塔转速表：舵机位置偏移（离停止位置多远）→ 转塔每秒转多少度，左转、右转分开。
 *
 * <p>连续旋转舵机的转速不是和偏移成正比的：中间有死区，偏大了又会饱和，左右两边也不一样快。
 * 所以用 "Test: Turret Speed Table" 在几个偏移下实测，查表时在相邻两档之间按直线插值
 * （偏移 0 当作 0 度/秒；比表里最大的偏移还大就按最大那档算）。只做逻辑，不碰硬件，方便单元测试。
 *
 * <p>文件格式（{@link #format()} / {@link #parse(String)}）：每行 {@code 偏移,向左度每秒,向右度每秒}，
 * {@code #} 开头的行是注释。{@link #parse(String)} 也认用 {@code ;} 隔开写在一行里的（Constants 里的默认表）。
 */
public final class TurretSpeedTable {
    private final double[] offsets;
    private final double[] leftDegPerSec;
    private final double[] rightDegPerSec;

    /**
     * @param offsets        偏移（正数，顺序随意，重复的只留第一个）
     * @param leftDegPerSec  每档往左转的速度（度/秒，正数；NaN 当 0）
     * @param rightDegPerSec 每档往右转的速度（度/秒，正数；NaN 当 0）
     */
    public TurretSpeedTable(double[] offsets, double[] leftDegPerSec, double[] rightDegPerSec) {
        if (offsets.length != leftDegPerSec.length || offsets.length != rightDegPerSec.length) {
            throw new IllegalArgumentException("偏移和两边速度的个数要一样");
        }
        Integer[] order = new Integer[offsets.length];
        for (int i = 0; i < order.length; i++) {
            order[i] = i;
        }
        Arrays.sort(order, (a, b) -> Double.compare(Math.abs(offsets[a]), Math.abs(offsets[b])));
        List<double[]> rows = new ArrayList<>();
        for (int index : order) {
            double offset = Math.abs(offsets[index]);
            if (Double.isNaN(offset) || offset == 0.0
                    || (!rows.isEmpty() && rows.get(rows.size() - 1)[0] == offset)) {
                continue;
            }
            rows.add(new double[] {offset, clean(leftDegPerSec[index]), clean(rightDegPerSec[index])});
        }
        this.offsets = new double[rows.size()];
        this.leftDegPerSec = new double[rows.size()];
        this.rightDegPerSec = new double[rows.size()];
        for (int i = 0; i < rows.size(); i++) {
            this.offsets[i] = rows.get(i)[0];
            this.leftDegPerSec[i] = rows.get(i)[1];
            this.rightDegPerSec[i] = rows.get(i)[2];
        }
    }

    private static double clean(double speed) {
        return Double.isNaN(speed) || Double.isInfinite(speed) ? 0.0 : Math.abs(speed);
    }

    public int size() {
        return offsets.length;
    }

    public double offsetAt(int i) {
        return offsets[i];
    }

    public double leftAt(int i) {
        return leftDegPerSec[i];
    }

    public double rightAt(int i) {
        return rightDegPerSec[i];
    }

    /**
     * @param offset 发给舵机的位置 - 停止位置（带符号，正 = 向左转）
     * @return 转塔转速（度/秒，带符号，向左为正）
     */
    public double degPerSec(double offset) {
        if (offset == 0.0 || Double.isNaN(offset) || offsets.length == 0) {
            return 0.0;
        }
        double speed = interpolate(Math.abs(offset), offset > 0.0 ? leftDegPerSec : rightDegPerSec);
        return offset > 0.0 ? speed : -speed;
    }

    private double interpolate(double offset, double[] speeds) {
        double prevOffset = 0.0;
        double prevSpeed = 0.0;
        for (int i = 0; i < offsets.length; i++) {
            if (offset <= offsets[i]) {
                double span = offsets[i] - prevOffset;
                return span <= 0.0 ? speeds[i] : prevSpeed + (speeds[i] - prevSpeed) * (offset - prevOffset) / span;
            }
            prevOffset = offsets[i];
            prevSpeed = speeds[i];
        }
        return prevSpeed;   // 比表里最大的偏移还大：按最大那档算（舵机转速本来就饱和了）
    }

    /**
     * 有转速表就查表，没有就用老办法：转速 = 系数 × 偏移（偏移在死区里当 0）。
     *
     * @param table                    转速表，null 或空表就用线性
     * @param offset                   位置偏移（带符号，正 = 向左）
     * @param linearDegPerSecPerOffset 线性系数（{@code TURRET_DEG_PER_SEC_PER_OFFSET}）
     * @param deadbandOffset           线性时的死区
     * @return 转速（度/秒，向左为正）
     */
    public static double degPerSec(TurretSpeedTable table, double offset,
                                   double linearDegPerSecPerOffset, double deadbandOffset) {
        if (Double.isNaN(offset)) {
            return 0.0;
        }
        if (table != null && table.size() > 0) {
            return table.degPerSec(offset);
        }
        return Math.abs(offset) < deadbandOffset ? 0.0 : linearDegPerSecPerOffset * offset;
    }

    /** 存成文本（见类说明里的格式）。 */
    public String format() {
        StringBuilder text = new StringBuilder();
        text.append("# 转塔转速表（Test: Turret Speed Table 测的）\n");
        text.append("# 偏移,向左度每秒,向右度每秒\n");
        for (int i = 0; i < offsets.length; i++) {
            text.append(String.format(Locale.US, "%.4f,%.2f,%.2f%n", offsets[i], leftDegPerSec[i], rightDegPerSec[i]));
        }
        return text.toString();
    }

    /** 从 {@link #format()} 的文本读回来；格式不对的行跳过。一行都没有返回 null。 */
    public static TurretSpeedTable parse(String text) {
        if (text == null) {
            return null;
        }
        List<double[]> rows = new ArrayList<>();
        for (String raw : text.split("\\r?\\n|;")) {
            String line = raw.trim();
            if (line.isEmpty() || line.startsWith("#")) {
                continue;
            }
            String[] parts = line.split(",");
            if (parts.length < 3) {
                continue;
            }
            try {
                rows.add(new double[] {
                        Double.parseDouble(parts[0].trim()),
                        Double.parseDouble(parts[1].trim()),
                        Double.parseDouble(parts[2].trim())});
            } catch (NumberFormatException ignored) {
                // 跳过这一行
            }
        }
        if (rows.isEmpty()) {
            return null;
        }
        double[] offsets = new double[rows.size()];
        double[] left = new double[rows.size()];
        double[] right = new double[rows.size()];
        for (int i = 0; i < rows.size(); i++) {
            offsets[i] = rows.get(i)[0];
            left[i] = rows.get(i)[1];
            right[i] = rows.get(i)[2];
        }
        TurretSpeedTable table = new TurretSpeedTable(offsets, left, right);
        return table.size() > 0 ? table : null;
    }
}
