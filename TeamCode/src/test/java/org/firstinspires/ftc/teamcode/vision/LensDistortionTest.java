package org.firstinspires.ftc.teamcode.vision;

import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class LensDistortionTest {
    // 2026-12-16 标定的 OV9281（1280x800）
    private final LensDistortion lens = new LensDistortion(-0.3374, 0.1161, -0.0013, 0.0045, -0.0173);
    private static final double FX = 682.23;

    @Test
    public void undistortInvertsDistortAcrossTheFrame() {
        // 画面最边缘大约是 x = 640 / 682 = 0.94（畸变前更大）
        for (double x = -0.9; x <= 0.9; x += 0.15) {
            for (double y = -0.6; y <= 0.6; y += 0.15) {
                double[] d = lens.distort(x, y);
                double[] u = lens.undistort(d[0], d[1]);
                assertArrayEquals(new double[] {x, y}, u, 1e-6);
            }
        }
    }

    @Test
    public void barrelDistortionSqueezesEdgesTowardCenter() {
        double[] d = lens.distort(0.8, 0.0);
        assertTrue(d[0] < 0.8);
        assertTrue(lens.magnification(0.8, 0.0) < 1.0);
        assertEquals(1.0, lens.magnification(0.0, 0.0), 1e-12);
    }

    @Test
    public void noDistortionLeavesPositionAlone() {
        LensDistortion none = new LensDistortion(0, 0, 0, 0, 0);
        assertArrayEquals(new double[] {3, -1, 50}, none.correctPosition(3, -1, 50), 0);
    }

    @Test
    public void correctsWhatAPinholeSolverSeesOffCenter() {
        // 真实位置：右前方 ~36°，100 英寸深
        double x = 72, y = -10, z = 100;
        double xu = x / z, yu = y / z;
        // 小孔解算看到的：方向是畸变后的方向；标签被缩小了 m 倍 → 以为远了 1/m
        double[] d = lens.distort(xu, yu);
        double sdkZ = z / lens.magnification(xu, yu);
        double[] seen = {d[0] * sdkZ, d[1] * sdkZ, sdkZ};

        double seenBearing = Math.toDegrees(Math.atan2(seen[0], seen[2]));
        double trueBearing = Math.toDegrees(Math.atan2(x, z));
        assertTrue("畸变会让偏角被低估", seenBearing < trueBearing - 3);

        double[] fixed = lens.correctPosition(seen[0], seen[1], seen[2]);
        assertArrayEquals(new double[] {x, y, z}, fixed, 1e-6);
    }

    @Test
    public void nearCenterCorrectionIsTiny() {
        // 正前方偏 1 个像素左右：校正应该几乎不动
        double[] fixed = lens.correctPosition(1.0 / FX * 100, 0, 100);
        assertEquals(1.0 / FX * 100, fixed[0], 1e-3);
        assertEquals(100, fixed[2], 1e-3);
    }
}
