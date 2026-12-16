package org.firstinspires.ftc.teamcode.subsystem;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class CameraLatencyCompensatorTest {
    private static final double EPS = 1e-9;
    private static final double LATENCY = 0.045;
    private CameraLatencyCompensator comp;

    @Before
    public void setUp() {
        comp = new CameraLatencyCompensator();
    }

    /** 摄像头以 100°/s 向左转，每 10 ms 记一次朝向，记到 t。 */
    private void turnLeftUntil(double t) {
        for (int i = 0; i * 0.01 <= t + 1e-12; i++) {
            comp.recordHeading(i * 0.01, 100.0 * i * 0.01);
        }
    }

    @Test
    public void noCorrectionWithoutFrameOrHistory() {
        assertEquals(5.0, comp.compensate(5.0), EPS);
        comp.recordHeading(0.0, 10.0);
        assertEquals(5.0, comp.compensate(5.0), EPS);
    }

    @Test
    public void standingStillNeedsNoCorrection() {
        for (int i = 0; i <= 20; i++) {
            comp.recordHeading(i * 0.01, 30.0);
        }
        comp.onFrame(1L, 0.2, LATENCY);
        assertEquals(5.0, comp.compensate(5.0), EPS);
    }

    @Test
    public void turningLeftShiftsTargetRight() {
        turnLeftUntil(0.2);
        comp.onFrame(1L, 0.2, LATENCY);
        // 45 ms 里向左转了 4.5°，目标在画面里实际该往右 4.5°
        assertEquals(4.5, comp.turnSinceCaptureDeg(), 1e-6);
        assertEquals(10.0 - 4.5, comp.compensate(10.0), 1e-6);
    }

    @Test
    public void sameFrameReadAgainGetsOlder() {
        turnLeftUntil(0.2);
        comp.onFrame(7L, 0.2, LATENCY);
        comp.recordHeading(0.21, 21.0);
        comp.recordHeading(0.22, 22.0);
        comp.onFrame(7L, 0.22, LATENCY);   // 还是同一帧：拍照时间不变
        assertEquals(6.5, comp.turnSinceCaptureDeg(), 1e-6);
        comp.onFrame(8L, 0.22, LATENCY);   // 新帧
        assertEquals(4.5, comp.turnSinceCaptureDeg(), 1e-6);
    }

    @Test
    public void interpolatesBetweenSamples() {
        comp.recordHeading(0.0, 0.0);
        comp.recordHeading(0.1, 10.0);
        comp.onFrame(1L, 0.1, LATENCY);   // 拍照在 0.055 → 5.5°
        assertEquals(4.5, comp.turnSinceCaptureDeg(), 1e-6);
    }

    @Test
    public void clearFrameDisablesCorrection() {
        turnLeftUntil(0.2);
        comp.onFrame(1L, 0.2, LATENCY);
        comp.clearFrame();
        assertEquals(10.0, comp.compensate(10.0), EPS);
    }
}
