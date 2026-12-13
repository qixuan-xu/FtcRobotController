package org.firstinspires.ftc.teamcode.subsystem;

import java.util.Locale;
import java.util.Set;

/**
 * 选哪个篮子口：只看自己联盟的，看到多个就选更高的，太低的不选。只做计算，不碰硬件，方便单元测试。
 *
 * <p>今年（BIOBUZZ）每个篮子口是一组 4 张标签（标签组），组的原点就是篮子口中心，SDK 标签库里一共四组：
 * {@code RED SCORING}、{@code RED AUDIENCE}、{@code BLUE AUDIENCE}、{@code BLUE SCORING}。
 * 标签会动，所以库里没有它们的场地位置，"高低"只能靠摄像头实时量：看标签组原点比摄像头高多少。
 */
public final class BasketSelector {
    private BasketSelector() { }

    /**
     * 某个联盟的标签组名字（和 SDK 标签库里的名字一致）。
     *
     * @param alliance "RED" 或 "BLUE"，大小写不敏感
     * @throws IllegalArgumentException 写成了别的
     */
    public static String[] clusterNames(String alliance) {
        String a = alliance == null ? "" : alliance.trim().toUpperCase(Locale.ROOT);
        if (!a.equals("RED") && !a.equals("BLUE")) {
            throw new IllegalArgumentException("AIM_ALLIANCE must be RED or BLUE, but was: " + alliance);
        }
        return new String[]{a + " SCORING", a + " AUDIENCE"};
    }

    /**
     * 标签组原点比摄像头高多少（英寸），按摄像头仰角修正过。
     *
     * @param forwardInches  AprilTag 位姿里的 y（摄像头正前方）
     * @param upInches       AprilTag 位姿里的 z（摄像头画面的上方）
     * @param cameraPitchDeg 摄像头朝上仰了多少度，向上为正，水平为 0
     */
    public static double heightAboveCamera(double forwardInches, double upInches, double cameraPitchDeg) {
        double pitch = Math.toRadians(cameraPitchDeg);
        return forwardInches * Math.sin(pitch) + upInches * Math.cos(pitch);
    }

    /**
     * 从看到的标签组里选一个。名字不在 {@code allowedUpperCase} 里的不选（别的联盟），
     * 比 {@code minHeightInches} 还低的不选，剩下的选最高的。
     *
     * @param names            看到的每个标签组的名字
     * @param heightsInches    对应的高度（{@link #heightAboveCamera}），和 names 一一对应
     * @param allowedUpperCase 允许的名字（要先转成大写）
     * @return 选中的下标；没有合适的返回 -1
     */
    public static int pickBest(String[] names, double[] heightsInches, Set<String> allowedUpperCase,
                               double minHeightInches) {
        int best = -1;
        for (int i = 0; i < names.length; i++) {
            if (names[i] == null || !allowedUpperCase.contains(names[i].trim().toUpperCase(Locale.ROOT))) {
                continue;
            }
            if (heightsInches[i] < minHeightInches) {
                continue;
            }
            if (best < 0 || heightsInches[i] > heightsInches[best]) {
                best = i;
            }
        }
        return best;
    }
}
