package org.firstinspires.ftc.teamcode.utils;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class GoalBearingTest {
    private static final double EPS = 1e-9;

    @Test
    public void goalStraightAheadIsZero() {
        assertEquals(0.0, GoalBearing.bearingDegrees(0, 0, 0, 10, 0, 0), EPS);
    }

    @Test
    public void goalOnTheRightIsNegativeBecauseLeftIsPositive() {
        // 项目坐标系 +Y 朝右。
        assertEquals(-90.0, GoalBearing.bearingDegrees(0, 0, 0, 0, 10, 0), EPS);
    }

    @Test
    public void goalOnTheLeftIsPositive() {
        assertEquals(90.0, GoalBearing.bearingDegrees(0, 0, 0, 0, -10, 0), EPS);
    }

    @Test
    public void turningLeftPutsTheOldForwardPointOnTheRight() {
        double heading = Math.toRadians(90.0);
        // 逆时针转 90° 后车头朝 -Y，原来的正前方 (+X) 在车的右边。
        assertEquals(-90.0, GoalBearing.bearingDegrees(0, 0, heading, 10, 0, 0), EPS);
        // 车头正对 -Y 方向的球门。
        assertEquals(0.0, GoalBearing.bearingDegrees(0, 0, heading, 0, -10, 0), EPS);
    }

    @Test
    public void bearingFollowsTheRobotPosition() {
        // 球门在 (10, 10)，机器人在 (10, 0)：球门在正右边。
        assertEquals(-90.0, GoalBearing.bearingDegrees(10, 0, 0, 10, 10, 0), EPS);
    }

    @Test
    public void mechanismYawIsSubtracted() {
        // 球门在车头左边 90°，转塔已经向左转了 60° → 还差 30°。
        assertEquals(30.0, GoalBearing.bearingDegrees(0, 0, 0, 0, -10, 60.0), EPS);
        // 转过头了 → 负数，要往回（向右）转。
        assertEquals(-30.0, GoalBearing.bearingDegrees(0, 0, 0, 0, -10, 120.0), EPS);
    }

    @Test
    public void resultIsWrappedIntoHalfOpenRange() {
        double bearing = GoalBearing.bearingDegrees(0, 0, 0, -10, 0, 0); // 正后方
        assertEquals(180.0, bearing, EPS);
        double wrapped = GoalBearing.bearingDegrees(0, 0, 0, 0, -10, -150.0); // 90 - (-150) = 240 → -120
        assertEquals(-120.0, wrapped, EPS);
    }

    @Test
    public void targetStraightAheadIsInFrontOfTheRobot() {
        double[] goal = GoalBearing.targetPosition(2, 3, 0, 0, 0, 10);

        assertEquals(12.0, goal[0], EPS);
        assertEquals(3.0, goal[1], EPS);
    }

    @Test
    public void targetOnTheLeftHasNegativeY() {
        // 向左看到偏角 +90°：目标在 -Y 方向。
        double[] goal = GoalBearing.targetPosition(0, 0, 0, 0, 90, 10);

        assertEquals(0.0, goal[0], EPS);
        assertEquals(-10.0, goal[1], EPS);
    }

    @Test
    public void turretYawAndBearingAddUp() {
        // 转塔向左转了 60°，摄像头里目标又偏左 30° → 车头左边 90°。
        double[] goal = GoalBearing.targetPosition(0, 0, 0, 60, 30, 10);

        assertEquals(0.0, goal[0], EPS);
        assertEquals(-10.0, goal[1], EPS);
    }

    @Test
    public void learnedPositionRoundTripsThroughBearing() {
        double x = 7.5;
        double y = -3.0;
        double heading = Math.toRadians(37.0);
        double yaw = -25.0;
        double bearing = 12.0;

        double[] goal = GoalBearing.targetPosition(x, y, heading, yaw, bearing, 80.0);

        assertEquals(bearing, GoalBearing.bearingDegrees(x, y, heading, goal[0], goal[1], yaw), 1e-9);
        assertEquals(80.0, Math.hypot(goal[0] - x, goal[1] - y), 1e-9);
    }

    @Test
    public void noOffsetMeansNoCompensation() {
        assertEquals(0.0, GoalBearing.exitOffsetDegrees(0.0, 100.0), EPS);
    }

    @Test
    public void exitOnTheLeftNeedsTheTargetLeftOfCenter() {
        // 偏移 5、距离 10 → sin(偏角) = 0.5 → 30°，正数 = 标签在画面中心偏左。
        assertEquals(30.0, GoalBearing.exitOffsetDegrees(5.0, 10.0), 1e-9);
    }

    @Test
    public void exitOnTheRightNeedsTheTargetRightOfCenter() {
        assertEquals(-30.0, GoalBearing.exitOffsetDegrees(-5.0, 10.0), 1e-9);
    }

    @Test
    public void closerTargetsNeedAMoreOffsetAngle() {
        double near = GoalBearing.exitOffsetDegrees(3.15, 60.0);
        double far = GoalBearing.exitOffsetDegrees(3.15, 140.0);

        assertTrue(near > far);
        assertEquals(3.01, near, 0.01);   // 8 厘米 ≈ 3.15 英寸，60 英寸远
        assertEquals(1.29, far, 0.01);
    }

    @Test
    public void exitOffsetPutsTheShotOnTheTarget() {
        double offset = 3.15;
        double range = 90.0;
        double bearing = GoalBearing.exitOffsetDegrees(offset, range);

        // 目标在摄像头中心线左边 range × sin(偏角)，正好等于出球口的偏移。
        assertEquals(offset, range * Math.sin(Math.toRadians(bearing)), 1e-9);
    }

    @Test
    public void invalidRangeGivesNoCompensationAndTinyRangeIsCapped() {
        assertEquals(0.0, GoalBearing.exitOffsetDegrees(3.0, 0.0), EPS);
        assertEquals(0.0, GoalBearing.exitOffsetDegrees(3.0, -5.0), EPS);
        assertEquals(0.0, GoalBearing.exitOffsetDegrees(3.0, Double.NaN), EPS);
        assertEquals(90.0, GoalBearing.exitOffsetDegrees(3.0, 1.0), 1e-9);
    }

    @Test
    public void standingOnTheGoalHasNoDirection() {
        assertTrue(Double.isNaN(GoalBearing.bearingDegrees(5, 5, 0.3, 5, 5, 0)));
    }
}
