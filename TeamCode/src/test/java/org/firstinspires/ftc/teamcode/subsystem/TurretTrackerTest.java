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
        // 开关在右端：往右（-1）转会碰到它，碰到时转塔在 -90°，从那里往左最多转 180°。
        turret.config.homeDirection = -1;
        turret.config.homeAngleDeg = -90.0;
        turret.config.rangeDeg = 180.0;
        turret.config.degPerSecPerOffset = 500.0;
        turret.config.deadbandOffset = 0.02;
        turret.config.homingOutput = 0.4;
        turret.config.homingTimeoutSeconds = 8.0;
        turret.config.softLimitEnabled = true;
    }

    private void homeNow() {
        turret.startHoming(0.0);
        turret.homingOutput(true, 0.1);
    }

    @Test
    public void startsUnhomedWithUnknownAngle() {
        assertFalse(turret.isHomed());
        assertTrue(Double.isNaN(turret.getAngleDeg()));
        assertTrue(Double.isNaN(turret.homingOutput(false, 0.0)));
    }

    @Test
    public void homingTurnsTowardTheSwitchUntilItIsPressed() {
        turret.startHoming(0.0);

        assertEquals(-0.4, turret.homingOutput(false, 0.5), EPS);
        assertTrue(turret.isHoming());
        assertFalse(turret.isHomed());

        assertEquals(0.0, turret.homingOutput(true, 1.0), EPS);
        assertFalse(turret.isHoming());
        assertTrue(turret.isHomed());
        assertEquals(-90.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void homingTowardTheLeftWhenTheSwitchIsOnTheLeft() {
        turret.config.homeDirection = 1;
        turret.startHoming(0.0);

        assertEquals(0.4, turret.homingOutput(false, 0.1), EPS);
    }

    @Test
    public void homingFailsAfterTheTimeoutAndStops() {
        turret.startHoming(0.0);

        assertEquals(-0.4, turret.homingOutput(false, 8.0), EPS);
        assertEquals(0.0, turret.homingOutput(false, 8.01), EPS);
        assertTrue(turret.hasHomingFailed());
        assertFalse(turret.isHomed());
        assertFalse(turret.isHoming());
    }

    @Test
    public void switchAlreadyPressedCompletesHomingImmediately() {
        turret.startHoming(5.0);

        assertEquals(0.0, turret.homingOutput(true, 5.0), EPS);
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
        assertEquals(-90.0, turret.getAngleDeg(), EPS);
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

        assertEquals(-75.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void negativeOffsetTurnsRightAndDecreasesTheAngle() {
        homeNow();
        turret.update(0.06, 1.0, false); // -60
        turret.update(-0.06, 0.5, false);

        assertEquals(-75.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void offsetInsideTheDeadbandDoesNotMoveTheEstimate() {
        homeNow();

        turret.update(0.01, 10.0, false);

        assertEquals(-90.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void pressingTheSwitchSnapsTheEstimateBackToHome() {
        homeNow();
        turret.update(0.06, 2.0, false); // 漂到 -30
        assertEquals(-30.0, turret.getAngleDeg(), EPS);

        turret.update(-0.06, 0.1, true);

        assertEquals(-90.0, turret.getAngleDeg(), EPS);
        assertTrue(turret.isHomed());
    }

    @Test
    public void pressingTheSwitchAlsoHomesAnUnhomedTurret() {
        turret.update(0.0, 0.02, true);

        assertTrue(turret.isHomed());
        assertEquals(-90.0, turret.getAngleDeg(), EPS);
    }

    @Test
    public void rangeEndsFollowTheHomeSide() {
        assertEquals(-90.0, turret.minAngleDeg(), EPS);
        assertEquals(90.0, turret.maxAngleDeg(), EPS);

        turret.config.homeDirection = 1;
        turret.config.homeAngleDeg = 90.0;
        assertEquals(-90.0, turret.minAngleDeg(), EPS);
        assertEquals(90.0, turret.maxAngleDeg(), EPS);
    }

    @Test
    public void pressedSwitchBlocksTurningFurtherIntoIt() {
        homeNow();

        assertEquals(0.0, turret.limitOutput(-0.5, true), EPS);
        // 往外转不受限。
        assertEquals(0.5, turret.limitOutput(0.5, true), EPS);
    }

    @Test
    public void switchBlocksEvenBeforeHoming() {
        assertEquals(0.0, turret.limitOutput(-0.5, true), EPS);
        assertEquals(-0.5, turret.limitOutput(-0.5, false), EPS);
    }

    @Test
    public void softLimitStopsAtTheFarEnd() {
        homeNow();
        turret.config.degPerSecPerOffset = 480.0; // 480 × 0.125 = 60 度/秒，数都能精确表示
        turret.update(0.125, 3.0, false); // -90 + 60×3 = 90，正好到头

        assertEquals(90.0, turret.getAngleDeg(), EPS);
        assertEquals(0.0, turret.limitOutput(0.5, false), EPS);
        // 往回转可以。
        assertEquals(-0.5, turret.limitOutput(-0.5, false), EPS);
    }

    @Test
    public void softLimitIsIgnoredBeforeHomingOrWhenDisabled() {
        assertEquals(0.5, turret.limitOutput(0.5, false), EPS);

        homeNow();
        turret.config.degPerSecPerOffset = 480.0;
        turret.update(0.125, 3.0, false);
        turret.config.softLimitEnabled = false;
        assertEquals(0.5, turret.limitOutput(0.5, false), EPS);
    }

    @Test
    public void zeroOutputStaysZero() {
        assertEquals(0.0, turret.limitOutput(0.0, true), EPS);
        assertEquals(0.0, turret.limitOutput(Double.NaN, false), EPS);
    }

    @Test
    public void calibrationFromTravelOffsetAndTime() {
        // 转了 180°，偏移 0.06，用了 6 秒 → 180 / (0.06 × 6) = 500
        assertEquals(500.0, TurretTracker.calibrateDegPerSecPerOffset(180.0, 0.06, 6.0), 1e-9);
        assertEquals(500.0, TurretTracker.calibrateDegPerSecPerOffset(-180.0, -0.06, 6.0), 1e-9);
        assertTrue(Double.isNaN(TurretTracker.calibrateDegPerSecPerOffset(180.0, 0.0, 6.0)));
        assertTrue(Double.isNaN(TurretTracker.calibrateDegPerSecPerOffset(180.0, 0.06, 0.0)));
    }
}
