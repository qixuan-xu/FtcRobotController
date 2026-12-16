package org.firstinspires.ftc.teamcode.subsystem;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class TurretTrackerTest {
    private static final double EPS = 1e-9;
    private TurretTracker turret;

    @Before
    public void setUp() {
        turret = new TurretTracker();
        // 开关在正中间（0°）：从开关往右最多 270°，往左最多 180°。归零先往右（-1）找。
        turret.config.homeDirection = -1;
        turret.config.homeAngleDeg = 0.0;
        turret.config.leftRangeDeg = 180.0;
        turret.config.rightRangeDeg = 270.0;
        turret.config.degPerSecPerOffset = 500.0;
        turret.config.deadbandOffset = 0.02;
        turret.config.homingOutput = 0.4;
        turret.config.homingSlowOutput = 0.1;
        turret.config.homingSettleSeconds = 0.3;
        turret.config.homingSlowTimeoutSeconds = 4.0;
        turret.config.homingTimeoutSeconds = 8.0;
        turret.config.softLimitEnabled = true;
    }

    private void homeNow() {
        turret.startHoming(0.0);
        turret.homingOutput(true, 0.1);   // 碰到开关 → 停稳
        turret.homingOutput(true, 0.5);   // 停稳了还压着 → 完成
        assertTrue(turret.isHomed());
        assertFalse(turret.isHoming());
    }

    @Test
    public void startsUnhomedWithUnknownAngle() {
        assertFalse(turret.isHomed());
        assertTrue(Double.isNaN(turret.getAngleDeg()));
        assertTrue(Double.isNaN(turret.homingOutput(false, 0.0)));
    }

    @Test
    public void homingTurnsTowardTheFirstDirectionUntilTheSwitchIsPressed() {
        turret.startHoming(0.0);

        assertEquals(-0.4, turret.homingOutput(false, 0.5), EPS);
        assertTrue(turret.isHoming());
        assertFalse(turret.isHomed());

        // 碰到开关：先停下等停稳，还不算完成。
        assertEquals(0.0, turret.homingOutput(true, 1.0), EPS);
        assertTrue(turret.isHoming());
        assertEquals(TurretTracker.HomingPhase.SETTLE, turret.getHomingPhase());
        assertEquals(0.0, turret.homingOutput(true, 1.2), EPS);
        assertTrue(turret.isHoming());

        // 停稳后还压着：完成。
        assertEquals(0.0, turret.homingOutput(true, 1.3), EPS);
        assertFalse(turret.isHoming());
        assertTrue(turret.isHomed());
        assertEquals(0.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void overshootCreepsBackSlowlyUntilStoppedOnTheSwitch() {
        turret.startHoming(0.0);
        assertEquals(-0.4, turret.homingOutput(false, 0.5), EPS);   // 往右快找
        assertEquals(0.0, turret.homingOutput(true, 1.0), EPS);     // 碰到，停

        // 停稳后开关松开了：往右冲过头了，往左慢慢回。
        assertEquals(0.0, turret.homingOutput(false, 1.2), EPS);
        assertEquals(0.1, turret.homingOutput(false, 1.3), EPS);
        assertEquals(TurretTracker.HomingPhase.CREEP, turret.getHomingPhase());
        assertEquals(0.1, turret.homingOutput(false, 2.0), EPS);

        // 慢回又碰到：再停稳检查。
        assertEquals(0.0, turret.homingOutput(true, 2.5), EPS);
        assertEquals(TurretTracker.HomingPhase.SETTLE, turret.getHomingPhase());
        assertEquals(0.0, turret.homingOutput(true, 2.85), EPS);
        assertTrue(turret.isHomed());
        assertFalse(turret.isHoming());
    }

    @Test
    public void slowOvershootReversesAgain() {
        turret.startHoming(0.0);
        turret.homingOutput(true, 1.0);                               // 往右快找碰到
        turret.homingOutput(false, 1.3);                              // 冲过头，往左慢回
        turret.homingOutput(true, 2.0);                               // 碰到
        // 慢回也冲过了一点（往左过头）：再往右慢慢回。
        assertEquals(-0.1, turret.homingOutput(false, 2.35), EPS);
        assertEquals(TurretTracker.HomingPhase.CREEP, turret.getHomingPhase());
    }

    @Test
    public void creepFailsAfterItsTimeout() {
        turret.startHoming(0.0);
        turret.homingOutput(true, 1.0);
        turret.homingOutput(false, 1.3);                              // 开始慢回

        assertEquals(0.1, turret.homingOutput(false, 5.3), EPS);
        assertEquals(0.0, turret.homingOutput(false, 5.31), EPS);
        assertTrue(turret.hasHomingFailed());
        assertFalse(turret.isHoming());
    }

    @Test
    public void homingStartsLeftWhenConfiguredSo() {
        turret.config.homeDirection = 1;
        turret.startHoming(0.0);

        assertEquals(0.4, turret.homingOutput(false, 0.1), EPS);
    }

    @Test
    public void homingReversesWhenTheFirstSideHasNoSwitch() {
        turret.startHoming(0.0);

        assertEquals(-0.4, turret.homingOutput(false, 8.0), EPS);
        // 第一段超时：掉头往左找，还在归零中。
        assertEquals(0.4, turret.homingOutput(false, 8.01), EPS);
        assertTrue(turret.isHoming());
        assertFalse(turret.hasHomingFailed());
        // 第二段有 2 倍时间。
        assertEquals(0.4, turret.homingOutput(false, 24.0), EPS);

        assertEquals(0.0, turret.homingOutput(true, 20.0), EPS);
        assertEquals(0.0, turret.homingOutput(true, 20.3), EPS);
        assertTrue(turret.isHomed());
    }

    @Test
    public void homingFailsAfterBothDirectionsAndStops() {
        turret.startHoming(0.0);
        turret.homingOutput(false, 8.01); // 掉头

        assertEquals(0.4, turret.homingOutput(false, 24.01), EPS);
        assertEquals(0.0, turret.homingOutput(false, 24.02), EPS);
        assertTrue(turret.hasHomingFailed());
        assertFalse(turret.isHomed());
        assertFalse(turret.isHoming());
    }

    @Test
    public void rehomingGoesStraightBackTowardTheSwitch() {
        homeNow();
        turret.update(-0.06, 2.0, false); // 往右到 -60°
        turret.startHoming(10.0);
        assertEquals(0.4, turret.homingOutput(false, 10.1), EPS); // 开关在左边

        homeNow();
        turret.config.homeDirection = 1;
        turret.update(0.06, 2.0, false); // 往左到 +60°
        turret.startHoming(20.0);
        assertEquals(-0.4, turret.homingOutput(false, 20.1), EPS); // 开关在右边
    }

    @Test
    public void switchAlreadyPressedCompletesAfterSettling() {
        turret.startHoming(5.0);

        assertEquals(0.0, turret.homingOutput(true, 5.0), EPS);
        assertFalse(turret.isHomed());
        assertEquals(0.0, turret.homingOutput(true, 5.35), EPS);
        assertTrue(turret.isHomed());
    }

    @Test
    public void startingHomingAgainForgetsTheOldAngle() {
        homeNow();
        turret.startHoming(10.0);

        assertFalse(turret.isHomed());
        assertTrue(Double.isNaN(turret.getAngleDeg()));
        assertFalse(turret.hasHomingFailed());
    }

    @Test
    public void cancelHomingStopsTheHomingOutput() {
        turret.startHoming(0.0);
        turret.cancelHoming();

        assertTrue(Double.isNaN(turret.homingOutput(false, 0.1)));
        assertFalse(turret.isHomed());
    }

    @Test
    public void clearHomeMakesTheAngleUnknownAgain() {
        homeNow();
        turret.clearHome();

        assertFalse(turret.isHomed());
        assertTrue(Double.isNaN(turret.getAngleDeg()));
        assertFalse(turret.isHoming());
    }

    @Test
    public void markHomedHereWorksWithoutASwitch() {
        turret.markHomedHere();

        assertTrue(turret.isHomed());
        assertEquals(0.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void angleDoesNotChangeBeforeHoming() {
        turret.update(0.06, 1.0, false);

        assertTrue(Double.isNaN(turret.getAngleDeg()));
    }

    @Test
    public void positiveOffsetTurnsLeftAndIncreasesTheAngle() {
        homeNow();

        // 500 度/秒/偏移 × 0.06 × 0.5 秒 = 15 度
        turret.update(0.06, 0.5, false);

        assertEquals(15.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void negativeOffsetTurnsRightAndDecreasesTheAngle() {
        homeNow();
        turret.update(0.06, 1.0, false); // +30
        turret.update(-0.06, 1.5, false);

        assertEquals(-15.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void offsetInsideTheDeadbandDoesNotMoveTheEstimate() {
        homeNow();

        turret.update(0.01, 10.0, false);

        assertEquals(0.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void passingOverTheSwitchSnapsTheEstimateBackToCenter() {
        homeNow();
        turret.update(-0.06, 4.0, false); // 估到 -120
        assertEquals(-120.0, turret.getAngleDeg(), EPS);

        turret.update(0.06, 0.1, true);

        assertEquals(0.0, turret.getAngleDeg(), EPS);
        assertTrue(turret.isHomed());
    }

    @Test
    public void pressingTheSwitchAlsoHomesAnUnhomedTurret() {
        turret.update(0.0, 0.02, true);

        assertTrue(turret.isHomed());
        assertEquals(0.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void rangeIs270RightAnd180Left() {
        assertEquals(-270.0, turret.minAngleDeg(), EPS);
        assertEquals(180.0, turret.maxAngleDeg(), EPS);
    }

    @Test
    public void pressedSwitchDoesNotBlockEitherDirection() {
        homeNow();

        assertEquals(-0.5, turret.limitOutput(-0.5), EPS);
        assertEquals(0.5, turret.limitOutput(0.5), EPS);
    }

    @Test
    public void softLimitStopsAtTheRightEnd() {
        homeNow();
        turret.config.degPerSecPerOffset = 480.0; // 480 × 0.125 = 60 度/秒，数都能精确表示
        turret.update(-0.125, 4.5, false); // 0 - 60×4.5 = -270，正好到右端

        assertEquals(-270.0, turret.getAngleDeg(), EPS);
        assertEquals(0.0, turret.limitOutput(-0.5), EPS);
        // 往回转可以。
        assertEquals(0.5, turret.limitOutput(0.5), EPS);
    }

    @Test
    public void softLimitStopsAtTheLeftEnd() {
        homeNow();
        turret.config.degPerSecPerOffset = 480.0;
        turret.update(0.125, 3.0, false); // 0 + 60×3 = 180，正好到左端

        assertEquals(180.0, turret.getAngleDeg(), EPS);
        assertEquals(0.0, turret.limitOutput(0.5), EPS);
        assertEquals(-0.5, turret.limitOutput(-0.5), EPS);
    }

    @Test
    public void softLimitIsIgnoredBeforeHomingOrWhenDisabled() {
        assertEquals(0.5, turret.limitOutput(0.5), EPS);

        homeNow();
        turret.config.degPerSecPerOffset = 480.0;
        turret.update(0.125, 3.0, false);
        turret.config.softLimitEnabled = false;
        assertEquals(0.5, turret.limitOutput(0.5), EPS);
    }

    @Test
    public void zeroOutputStaysZero() {
        assertEquals(0.0, turret.limitOutput(0.0), EPS);
        assertEquals(0.0, turret.limitOutput(Double.NaN), EPS);
    }

    /** 把转塔估算角度设到 deg（从开关出发按 480 度/秒/偏移 × 0.125 = 60 度/秒走过去）。 */
    private void homeAndMoveTo(double deg) {
        homeNow();
        turret.config.degPerSecPerOffset = 480.0;
        turret.update(Math.signum(deg) * 0.125, Math.abs(deg) / 60.0, false);
        assertEquals(deg, turret.getAngleDeg(), 1e-6);
    }

    @Test
    public void aimUsesPidWhenTheTargetIsInRange() {
        homeAndMoveTo(90.0);

        assertEquals(0.3, turret.planAimOutput(60.0, 0.3, 0.6), EPS); // 目标 150°，在行程里
        assertFalse(turret.isUnwinding());
    }

    @Test
    public void targetPastTheLeftLimitWrapsAroundToTheRight() {
        homeAndMoveTo(174.0);

        // 目标 174 + 12 = 186°，超出左端 180° 6°（> 余量 5°）→ 去 186 - 360 = -174°，往右绕。
        assertEquals(-0.6, turret.planAimOutput(12.0, 0.3, 0.6), EPS);
        assertTrue(turret.isUnwinding());
        assertEquals(-174.0, turret.getUnwindGoalDeg(), 1e-6);
    }

    @Test
    public void targetPastTheRightLimitWrapsAroundToTheLeft() {
        homeAndMoveTo(-264.0);

        // 目标 -264 - 12 = -276°，超出右端 -270° → 去 -276 + 360 = 84°，往左绕。
        assertEquals(0.6, turret.planAimOutput(-12.0, -0.3, 0.6), EPS);
        assertEquals(84.0, turret.getUnwindGoalDeg(), 1e-6);
    }

    @Test
    public void slightlyPastTheLimitStaysOnPid() {
        homeAndMoveTo(178.0);

        assertEquals(0.2, turret.planAimOutput(4.0, 0.2, 0.6), EPS); // 182°，只超 2°
        assertFalse(turret.isUnwinding());
    }

    @Test
    public void unwindKeepsGoingWhenTheTargetIsOutOfSightThenHandsBackToPid() {
        homeAndMoveTo(174.0);
        turret.planAimOutput(12.0, 0.3, 0.6); // 目标 -174°

        // 往右绕的路上看不到目标：继续绕。
        turret.update(-0.125, 300.0 / 60.0, false); // 到 -126°
        assertEquals(-0.6, turret.planAimOutput(Double.NaN, 0.0, 0.6), EPS);

        turret.update(-0.125, 40.0 / 60.0, false); // 到 -166°，离目标 8° < 10°
        assertEquals(0.0, turret.planAimOutput(Double.NaN, 0.0, 0.6), EPS);
        assertFalse(turret.isUnwinding());
    }

    @Test
    public void unwindHandsBackOnceTheTargetIsDirectlyReachable() {
        homeAndMoveTo(174.0);
        turret.planAimOutput(12.0, 0.3, 0.6);
        turret.update(-0.125, 174.0 / 60.0, false); // 绕到 0°

        // 预瞄说目标在右边 174°（-174°，在行程里）→ 交回 PID。
        assertEquals(-0.5, turret.planAimOutput(-174.0, -0.5, 0.6), EPS);
        assertFalse(turret.isUnwinding());
    }

    @Test
    public void unwindIsOffBeforeHomingOrWhenDisabled() {
        assertEquals(0.3, turret.planAimOutput(500.0, 0.3, 0.6), EPS);

        homeAndMoveTo(174.0);
        turret.config.unwindEnabled = false;
        assertEquals(0.3, turret.planAimOutput(12.0, 0.3, 0.6), EPS);
        assertFalse(turret.isUnwinding());
    }

    @Test
    public void unwindRunsFullSpeedThenSlowsDownNearTheGoal() {
        turret.config.unwindSlowdownDeg = 60.0;
        assertEquals(0.0, turret.unwindOffset(0.5, 0.2), EPS);   // 不在绕

        homeAndMoveTo(-264.0);
        turret.planAimOutput(-12.0, -0.3, 1.0);                  // 目标 84°，往左绕
        assertEquals(0.5, turret.unwindOffset(0.5, 0.2), EPS);   // 还差 348°：满速

        turret.update(0.125, 318.0 / 60.0, false);               // 到 54°，还差 30°
        assertEquals(0.35, turret.unwindOffset(0.5, 0.2), 1e-6); // 0.2 + 0.3 × 30/60
    }

    @Test
    public void unwindOffsetPointsRightWhenTheGoalIsOnTheRight() {
        homeAndMoveTo(174.0);
        turret.planAimOutput(12.0, 0.3, 1.0);                    // 目标 -174°
        assertEquals(-0.5, turret.unwindOffset(0.5, 0.2), EPS);
    }

    @Test
    public void cancelAndRehomeStopUnwinding() {
        homeAndMoveTo(174.0);
        turret.planAimOutput(12.0, 0.3, 0.6);
        turret.cancelUnwind();
        assertFalse(turret.isUnwinding());

        turret.planAimOutput(12.0, 0.3, 0.6);
        turret.startHoming(1.0);
        assertFalse(turret.isUnwinding());
    }

    @Test
    public void calibrationFromTravelOffsetAndTime() {
        // 转了 270°，偏移 0.06，用了 9 秒 → 270 / (0.06 × 9) = 500
        assertEquals(500.0, TurretTracker.calibrateDegPerSecPerOffset(270.0, 0.06, 9.0), 1e-9);
        assertEquals(500.0, TurretTracker.calibrateDegPerSecPerOffset(-270.0, -0.06, 9.0), 1e-9);
        assertTrue(Double.isNaN(TurretTracker.calibrateDegPerSecPerOffset(270.0, 0.0, 9.0)));
        assertTrue(Double.isNaN(TurretTracker.calibrateDegPerSecPerOffset(270.0, 0.06, 0.0)));
    }
}
