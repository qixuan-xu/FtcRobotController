package org.firstinspires.ftc.teamcode.vision;

/**
 * 镜头畸变校正（OpenCV 的 k1 k2 p1 p2 k3 模型，坐标都是归一化坐标 x = X/Z, y = Y/Z）。
 *
 * <p>SDK 的 AprilTag 按"没有畸变"的小孔模型算位姿，所以：
 * <ul>
 *   <li>方向：它算出来的方向其实是<b>畸变后</b>的方向（广角镜头边缘的东西被往中间挤，偏角被低估）；</li>
 *   <li>远近：画面边缘的东西被缩小了，它以为更远。</li>
 * </ul>
 * {@link #correctPosition} 把方向反畸变回去，再按那个位置的局部缩放把深度改回来。
 * 标签 / 标签组在画面里不大时这是很好的近似；标签的朝向（yaw/pitch/roll）不改。
 */
public final class LensDistortion {
    private final double k1;
    private final double k2;
    private final double p1;
    private final double p2;
    private final double k3;

    public LensDistortion(double k1, double k2, double p1, double p2, double k3) {
        this.k1 = k1;
        this.k2 = k2;
        this.p1 = p1;
        this.p2 = p2;
        this.k3 = k3;
    }

    public boolean isIdentity() {
        return k1 == 0 && k2 == 0 && p1 == 0 && p2 == 0 && k3 == 0;
    }

    /** 没畸变的归一化坐标 → 镜头实际成像的位置。 */
    public double[] distort(double x, double y) {
        double r2 = x * x + y * y;
        double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
        double xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        double yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
        return new double[] {xd, yd};
    }

    /** {@link #distort} 反过来（迭代，和 OpenCV undistortPoints 同一个办法）。 */
    public double[] undistort(double xd, double yd) {
        double x = xd;
        double y = yd;
        for (int i = 0; i < 50; i++) {
            double r2 = x * x + y * y;
            double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
            if (!(radial > 0.05)) {
                break; // 离中心太远，模型已经不成立了，别发散
            }
            double dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
            double dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
            double nx = (xd - dx) / radial;
            double ny = (yd - dy) / radial;
            if (Math.abs(nx - x) < 1e-12 && Math.abs(ny - y) < 1e-12) {
                x = nx;
                y = ny;
                break;
            }
            x = nx;
            y = ny;
        }
        return new double[] {x, y};
    }

    /**
     * 在没畸变的归一化位置 (x, y) 附近，镜头把小东西放大 / 缩小了多少（&lt; 1 = 缩小）。
     * 径向和切向缩放不一样，取几何平均（AprilTag 估距离时两个方向都用）。
     */
    public double magnification(double x, double y) {
        double r2 = x * x + y * y;
        double tangential = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
        double radialDerivative = 1 + r2 * (3 * k1 + r2 * (5 * k2 + r2 * 7 * k3));
        double m = tangential * radialDerivative;
        return m > 0 ? Math.sqrt(m) : 1.0;
    }

    /**
     * 校正 SDK 按小孔模型算出来的位置（摄像头坐标，OpenCV 方向：x 右、y 下、z 前，单位随意）。
     *
     * @return 校正后的 {x, y, z}；z &lt;= 0（在摄像头后面）就原样返回
     */
    public double[] correctPosition(double x, double y, double z) {
        if (!(z > 0) || isIdentity()) {
            return new double[] {x, y, z};
        }
        double[] u = undistort(x / z, y / z);
        double depth = z * magnification(u[0], u[1]);
        return new double[] {u[0] * depth, u[1] * depth, depth};
    }
}
