package org.firstinspires.ftc.teamcode.utils;

/**
 * Limits how fast a value is allowed to change between updates (a slew-rate / ramp limiter).
 *
 * <p>Used on the drive command channels so the wheels can't jump from 0 to full power in a
 * single loop. That protects the gearboxes, reduces wheel slip, and avoids the current spikes
 * that cause voltage brown-outs.
 *
 * <p>The limit here is "max change per call" (per control loop), matching
 * {@link Constants#MAX_ACCELERATION}. Call {@link #calculate(double)} once per loop.
 */
public class SlewRateLimiter {
    private double maxDelta;
    private double previous;

    /** @param maxDelta maximum change allowed per call (absolute). */
    public SlewRateLimiter(double maxDelta) {
        this.maxDelta = Math.abs(maxDelta);
        this.previous = 0.0;
    }

    /** Updates the max change allowed per call (lets live Dashboard tuning take effect). */
    public void setMaxDelta(double maxDelta) {
        this.maxDelta = Math.abs(maxDelta);
    }

    /**
     * @param target the desired value this loop
     * @return the target clamped so it moved at most {@code maxDelta} from the previous output
     */
    public double calculate(double target) {
        double delta = target - previous;
        if (delta > maxDelta) {
            delta = maxDelta;
        } else if (delta < -maxDelta) {
            delta = -maxDelta;
        }
        previous += delta;
        return previous;
    }

    /** Resets the internal state so the next output starts from {@code value}. */
    public void reset(double value) {
        this.previous = value;
    }

    /** Resets the internal state to zero. */
    public void reset() {
        reset(0.0);
    }
}
