package org.firstinspires.ftc.teamcode.utils;

/**
 * Limits how fast a value is allowed to change between updates (a slew-rate / ramp limiter).
 *
 * <p>Used on the drive command channels so the wheels can't jump from 0 to full power in a
 * single loop. That protects the gearboxes, reduces wheel slip, and avoids the current spikes
 * that cause voltage brown-outs.
 *
 * <p>The limit is expressed as change per second, so behavior remains stable when the
 * OpMode loop rate changes. Call {@link #calculate(double)} once per loop.
 */
public class SlewRateLimiter {
    private double ratePerSecond;
    private double previous;
    private long lastNanos;

    /** @param ratePerSecond maximum absolute output change per second. */
    public SlewRateLimiter(double ratePerSecond) {
        this.ratePerSecond = Math.abs(ratePerSecond);
        this.previous = 0.0;
        this.lastNanos = 0L;
    }

    /** Updates the maximum change per second (lets live Dashboard tuning take effect). */
    public void setRatePerSecond(double ratePerSecond) {
        this.ratePerSecond = Math.abs(ratePerSecond);
    }

    /**
     * @param target the desired value this loop
     * @return the target clamped according to elapsed real time
     */
    public double calculate(double target) {
        long now = System.nanoTime();
        // Cap long pauses (INIT, debugger stops, or a different command owning the drive) so
        // the first update cannot spend accumulated idle time and jump straight to full power.
        double dtSeconds = lastNanos == 0L ? 0.0 : MathUtils.clamp(
                (now - lastNanos) / 1_000_000_000.0, 0.0, 0.1);
        lastNanos = now;
        return calculate(target, dtSeconds);
    }

    /** Deterministic overload for simulation and tests. */
    public double calculate(double target, double dtSeconds) {
        double maxDelta = ratePerSecond * Math.max(0.0, dtSeconds);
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
        this.lastNanos = 0L;
    }

    /** Resets the internal state to zero. */
    public void reset() {
        reset(0.0);
    }
}
