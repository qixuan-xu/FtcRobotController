package org.firstinspires.ftc.teamcode.utils;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class SlewRateLimiterTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void rateIsIndependentOfLoopFrequency() {
        SlewRateLimiter fiftyHertz = new SlewRateLimiter(2.0);
        SlewRateLimiter hundredHertz = new SlewRateLimiter(2.0);

        double output50 = 0.0;
        for (int i = 0; i < 25; i++) {
            output50 = fiftyHertz.calculate(1.0, 0.02);
        }

        double output100 = 0.0;
        for (int i = 0; i < 50; i++) {
            output100 = hundredHertz.calculate(1.0, 0.01);
        }

        assertEquals(1.0, output50, EPSILON);
        assertEquals(output50, output100, EPSILON);
    }

    @Test
    public void negativeTimeDoesNotMoveOutput() {
        SlewRateLimiter limiter = new SlewRateLimiter(2.0);
        assertEquals(0.0, limiter.calculate(1.0, -1.0), EPSILON);
    }

    @Test
    public void firstRealTimeSampleCannotSpendInitWaitTime() {
        SlewRateLimiter limiter = new SlewRateLimiter(2.0);
        assertEquals(0.0, limiter.calculate(1.0), EPSILON);

        limiter.reset();
        assertEquals(0.0, limiter.calculate(1.0), EPSILON);
    }
}
