package org.firstinspires.ftc.teamcode.subsystem;

import org.firstinspires.ftc.teamcode.subsystem.AimFallbackPolicy.Source;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class AimFallbackPolicyTest {
    private AimFallbackPolicy policy;

    @Before
    public void setUp() {
        policy = new AimFallbackPolicy();
        policy.configureLostHold(true, 1.5, 10.0);
    }

    @Test
    public void seeingTheTargetAlwaysUsesVision() {
        assertEquals(Source.VISION, policy.decide(true, 3.0, 40.0, 0.0));
    }

    @Test
    public void neverSeenAndNoPreAimDoesNothing() {
        assertEquals(Source.NONE, policy.decide(false, 0.0, Double.NaN, 0.0));
    }

    @Test
    public void targetLostAtTheLeftEdgeKeepsTurningLeft() {
        policy.decide(true, 20.0, Double.NaN, 1.0);

        assertEquals(Source.LOST_HOLD, policy.decide(false, 0.0, Double.NaN, 1.2));
        assertEquals(1.0, policy.holdDirection(), 0.0);
    }

    @Test
    public void targetLostAtTheRightEdgeKeepsTurningRight() {
        policy.decide(true, -18.0, Double.NaN, 1.0);

        assertEquals(Source.LOST_HOLD, policy.decide(false, 0.0, Double.NaN, 1.2));
        assertEquals(-1.0, policy.holdDirection(), 0.0);
    }

    @Test
    public void holdStopsAfterTheConfiguredTime() {
        policy.decide(true, 20.0, Double.NaN, 1.0);

        assertEquals(Source.LOST_HOLD, policy.decide(false, 0.0, Double.NaN, 2.5));
        assertEquals(Source.NONE, policy.decide(false, 0.0, Double.NaN, 2.51));
    }

    @Test
    public void flickerNearTheCenterDoesNotStartTurning() {
        // 已经对准（偏角很小）时标签被挡一下，不能随机往一边转。
        policy.decide(true, 1.0, Double.NaN, 1.0);

        assertEquals(Source.NONE, policy.decide(false, 0.0, Double.NaN, 1.1));
    }

    @Test
    public void disabledHoldDoesNothing() {
        policy.configureLostHold(false, 1.5, 10.0);
        policy.decide(true, 20.0, Double.NaN, 1.0);

        assertEquals(Source.NONE, policy.decide(false, 0.0, Double.NaN, 1.1));
    }

    @Test
    public void preAimBeatsLostHoldWhenAvailable() {
        policy.decide(true, 20.0, Double.NaN, 1.0);

        assertEquals(Source.PRE_AIM, policy.decide(false, 0.0, -35.0, 1.1));
    }

    @Test
    public void nonFinitePreAimIsTreatedAsUnavailable() {
        policy.decide(true, 20.0, Double.NaN, 1.0);

        assertEquals(Source.LOST_HOLD, policy.decide(false, 0.0, Double.POSITIVE_INFINITY, 1.1));
        assertEquals(Source.LOST_HOLD, policy.decide(false, 0.0, Double.NaN, 1.1));
    }

    @Test
    public void forgetTargetCancelsTheHold() {
        policy.decide(true, 20.0, Double.NaN, 1.0);
        policy.forgetTarget();

        assertEquals(Source.NONE, policy.decide(false, 0.0, Double.NaN, 1.1));
    }
}
