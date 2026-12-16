package org.firstinspires.ftc.teamcode.subsystem;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class TurretSpeedCalibratorTest {
    private static final double EPS = 1e-6;
    private static final double DT = 0.01;
    private static final double SWITCH_WIDTH_DEG = 5.0;

    private TurretSpeedCalibrator cal;
    private double now;

    /** 模拟的转塔：转速 = 系数 × 偏移，偏移小于死区不转；开关在 0°–5° 之间压着。 */
    private double angleDeg;
    private double leftDegPerSecPerOffset;
    private double rightDegPerSecPerOffset;
    private double deadOffset;
    private double offset;

    @Before
    public void setUp() {
        cal = new TurretSpeedCalibrator(0.02, 0.05, 0.5);   // 测的顺序：左 0.5、0.05、0.02，右 0.5、0.05、0.02
        cal.settings.spinUpSeconds = 0.5;
        cal.settings.pauseSeconds = 0.5;
        cal.settings.maxRevolutions = 3;
        cal.settings.minMeasureSeconds = 6.0;
        cal.settings.stepTimeoutSeconds = 90.0;
        cal.settings.minEdgeGapSeconds = 0.25;
        cal.settings.chainSteps = true;
        // 像 Axon MAX + 5:1：满速 0.5 → 100 度/秒；向右慢 10%；0.03 以下不转。
        leftDegPerSecPerOffset = 200.0;
        rightDegPerSecPerOffset = 180.0;
        deadOffset = 0.03;
        angleDeg = 100.0;   // 开始时离开关挺远
        now = 0.0;
        cal.start(now);
    }

    private boolean pressed() {
        double a = ((angleDeg % 360.0) + 360.0) % 360.0;
        return a < SWITCH_WIDTH_DEG;
    }

    private void tick() {
        now += DT;
        if (Math.abs(offset) >= deadOffset) {
            angleDeg += (offset > 0 ? leftDegPerSecPerOffset : rightDegPerSecPerOffset) * offset * DT;
        }
        offset = cal.update(pressed(), now);
    }

    private void runFor(double seconds) {
        double end = now + seconds;
        while (now < end - 1e-9) {
            tick();
        }
    }

    /** 一直转，直到这一档记下结果（或者测完）；最多 maxSeconds 秒。 */
    private void runUntilRecorded(double maxSeconds) {
        String before = cal.getLastResult();
        double end = now + maxSeconds;
        while (now < end && cal.isRunning() && cal.getLastResult().equals(before)) {
            tick();
        }
        assertTrue("这一档没测完", !cal.getLastResult().equals(before) || !cal.isRunning());
    }

    @Test
    public void startsWithTheFastestLeftStep() {
        assertEquals(0.5, cal.update(false, 0.01), EPS);
        assertTrue(cal.isRunning());
        assertEquals(TurretSpeedCalibrator.Phase.SPIN_UP, cal.getPhase());
    }

    @Test
    public void fullRunMeasuresBothDirectionsAndSkipsTheDeadStep() {
        runFor(2000.0);

        assertTrue(cal.isDone());
        assertEquals(0.0, cal.currentOffset(), EPS);
        TurretSpeedTable table = cal.table();   // 行按偏移从小到大：0.02、0.05、0.5
        assertEquals(100.0, table.leftAt(2), 1.0);
        assertEquals(10.0, table.leftAt(1), 0.2);
        assertEquals(0.0, table.leftAt(0), EPS);
        assertEquals(90.0, table.rightAt(2), 1.0);
        assertEquals(9.0, table.rightAt(1), 0.2);
        assertEquals(0.0, table.rightAt(0), EPS);
    }

    @Test
    public void nextStepInTheSameDirectionStartsCountingRightAway() {
        runUntilRecorded(60.0);   // 左 0.5 测完，正压着开关

        assertEquals(TurretSpeedCalibrator.Phase.MEASURE, cal.getPhase());
        assertEquals(0.05, cal.currentOffset(), EPS);
    }

    @Test
    public void slowStepTakesAboutOneLap() {
        runUntilRecorded(60.0);           // 左 0.5
        double start = now;
        runUntilRecorded(120.0);          // 左 0.05：10 度/秒，一圈 36 秒

        assertEquals(10.0, cal.table().leftAt(1), 0.2);
        assertEquals(36.0, now - start, 0.5);   // 接着数，不用先等一圈
    }

    @Test
    public void withoutChainingEachStepWaitsForTheSwitchAgain() {
        cal.settings.chainSteps = false;
        runUntilRecorded(60.0);

        assertEquals(TurretSpeedCalibrator.Phase.SPIN_UP, cal.getPhase());
        runUntilRecorded(150.0);
        assertEquals(10.0, cal.table().leftAt(1), 0.2);
    }

    @Test
    public void slowLapLongerThanTheOldTimeoutIsStillMeasured() {
        // 0.03 档左右：200 × 0.03 = 6 度/秒 → 一圈 60 秒，开始时离开关 350°（差不多一整圈）。
        cal = new TurretSpeedCalibrator(0.03);
        cal.settings.stepTimeoutSeconds = 90.0;
        angleDeg = 10.0;
        offset = 0.0;
        cal.start(now);
        runUntilRecorded(200.0);

        assertEquals(6.0, cal.table().leftAt(0), 0.1);
    }

    @Test
    public void deadStepRecordsZeroAfterTheTimeoutAndSkipsToTheOtherSide() {
        deadOffset = 1.0;   // 怎么发都不转
        runUntilRecorded(100.0);

        TurretSpeedTable table = cal.table();
        assertEquals(0.0, table.leftAt(0), EPS);
        assertEquals(0.0, table.leftAt(1), EPS);
        assertEquals(0.0, table.leftAt(2), EPS);
        assertEquals(TurretSpeedCalibrator.Phase.PAUSE, cal.getPhase());
        assertEquals(0.0, cal.currentOffset(), EPS);
        runFor(0.6);
        assertEquals(-0.5, cal.currentOffset(), EPS);
    }

    @Test
    public void switchHeldAtStartIsNotARevolution() {
        // 一开机开关就压着，之后不转：不能把"一直压着"当成压下。
        for (int i = 0; i < 9200; i++) {
            now += DT;
            cal.update(true, now);
        }
        assertEquals(0.0, cal.table().leftAt(2), EPS);
    }

    @Test
    public void bouncesAreIgnored() {
        for (int i = 0; i < 60; i++) {           // 转起来，进入等开关
            cal.update(false, now += DT);
        }
        cal.update(true, now += DT);             // 第一次压下：开始计时
        cal.update(false, now += DT);
        cal.update(true, now += DT);             // 抖了一下（隔 0.02 秒），不算一圈
        assertEquals(TurretSpeedCalibrator.Phase.MEASURE, cal.getPhase());
        assertEquals(0, cal.getRevolutions());
    }

    @Test
    public void abortStopsTheServo() {
        runFor(1.0);
        cal.abort();

        assertFalse(cal.isRunning());
        assertEquals(0.0, cal.update(true, now + 0.1), EPS);
        assertEquals(0.0, cal.currentOffset(), EPS);
    }
}
