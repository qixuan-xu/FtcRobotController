package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.utils.Constants;

/**
 * Quadrature encoder wrapper for dead-wheel odometry pods and drive motors.
 *
 * <p>Reads raw ticks from a {@link DcMotor} encoder port and converts them to inches.
 * A {@link TickSource} seam lets unit tests and the simulator feed synthetic tick
 * values without needing real hardware.
 */
public class Encoder {

    /** Source of raw encoder ticks. {@code DcMotor::getCurrentPosition} in hardware mode. */
    public interface TickSource {
        int getTicks();
    }

    private final TickSource source;
    private final double inchesPerTick;
    private boolean reversed;

    /**
     * Hardware constructor for an odometry dead-wheel pod (uses odo pod conversion).
     * @param motor the DcMotor port the encoder is plugged into
     */
    public Encoder(DcMotor motor) {
        this(motor::getCurrentPosition, Constants.odoInchesPerTick());
    }

    /**
     * Hardware constructor with an explicit conversion factor.
     * @param motor the DcMotor port the encoder is plugged into
     * @param inchesPerTick inches travelled per encoder tick
     */
    public Encoder(DcMotor motor, double inchesPerTick) {
        this(motor::getCurrentPosition, inchesPerTick);
    }

    /**
     * Generic constructor (used by hardware constructors, tests and the simulator).
     * @param source raw tick supplier
     * @param inchesPerTick inches travelled per encoder tick
     */
    public Encoder(TickSource source, double inchesPerTick) {
        this.source = source;
        this.inchesPerTick = inchesPerTick;
    }

    /** Reverses the counting direction so "positive" matches the robot convention. */
    public void setReversed(boolean reversed) {
        this.reversed = reversed;
    }

    /** @return raw signed ticks (direction applied). */
    public int getTicks() {
        int ticks = source.getTicks();
        return reversed ? -ticks : ticks;
    }

    /** @return distance travelled in inches (direction applied). */
    public double getInches() {
        return getTicks() * inchesPerTick;
    }
}
