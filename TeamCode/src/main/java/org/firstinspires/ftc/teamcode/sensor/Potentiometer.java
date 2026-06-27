package org.firstinspires.ftc.teamcode.sensor;

import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

/**
 * Potentiometer sensor class for FTC robot.
 * Used to measure linear position (e.g., extension distance).
 *
 * <p>Two modes:
 * <ul>
 *   <li>Hardware mode: pass a {@link AnalogInput} and the position is read live from
 *       the analog voltage (voltage / maxVoltage maps to 0.0 - 1.0).</li>
 *   <li>Simulation mode: no sensor; {@link #setPosition(double)} feeds a value for the
 *       Swing simulator and unit tests.</li>
 * </ul>
 */
public class Potentiometer {
    private final AnalogInput sensor;   // null in simulation mode
    private final double maxVoltage;    // full-scale voltage of the sensor

    private double currentPosition;     // 0.0 to 1.0 (simulated position)
    private double maxDistance;         // maximum distance in inches
    private double offset;              // offset in inches

    /**
     * Hardware constructor with default range/offset from Constants.
     * @param sensor the analog input wired to the potentiometer
     */
    public Potentiometer(AnalogInput sensor) {
        this(sensor, Constants.POTENTIOMETER_MAX_DISTANCE, Constants.POTENTIOMETER_DEFAULT_OFFSET);
    }

    /**
     * Hardware constructor.
     * @param sensor the analog input wired to the potentiometer
     * @param maxDistance maximum measurable distance in inches
     * @param offset offset in inches (zero position)
     */
    public Potentiometer(AnalogInput sensor, double maxDistance, double offset) {
        this.sensor = sensor;
        double max = (sensor != null) ? sensor.getMaxVoltage() : 0.0;
        this.maxVoltage = (max > 0.0) ? max : 3.3; // REV analog rail defaults to 3.3V
        this.maxDistance = maxDistance;
        this.offset = offset;
        this.currentPosition = 0.0;
    }

    /**
     * Simulation constructor.
     * @param maxDistance maximum measurable distance in inches
     * @param offset offset in inches (zero position)
     */
    public Potentiometer(double maxDistance, double offset) {
        this.sensor = null;
        this.maxVoltage = 3.3;
        this.maxDistance = maxDistance;
        this.offset = offset;
        this.currentPosition = 0.0;
    }

    /**
     * Simulation constructor with default offset of 0.
     * @param maxDistance maximum measurable distance in inches
     */
    public Potentiometer(double maxDistance) {
        this(maxDistance, 0.0);
    }

    /**
     * Simulation constructor with default values from Constants.
     */
    public Potentiometer() {
        this(Constants.POTENTIOMETER_MAX_DISTANCE, Constants.POTENTIOMETER_DEFAULT_OFFSET);
    }

    /**
     * Get the current position in inches.
     * @return current position in inches
     */
    public double getDistance() {
        return getNormalizedPosition() * maxDistance + offset;
    }

    /**
     * Get the normalized position (0.0 to 1.0).
     * In hardware mode this reads the live analog voltage; otherwise the simulated value.
     * @return normalized position
     */
    public double getNormalizedPosition() {
        if (sensor != null) {
            return MathUtils.clamp(sensor.getVoltage() / maxVoltage, 0.0, 1.0);
        }
        return currentPosition;
    }

    /**
     * Set the current position (for simulation/testing only).
     * @param position normalized position (0.0 to 1.0)
     */
    public void setPosition(double position) {
        this.currentPosition = MathUtils.clamp(position, 0.0, 1.0);
    }

    /**
     * Calibrate the potentiometer so the current reading becomes zero.
     */
    public void calibrateZero() {
        this.offset = -getNormalizedPosition() * maxDistance;
    }

    /**
     * Check if potentiometer is at maximum position.
     * @return true if at max
     */
    public boolean isAtMax() {
        return getNormalizedPosition() >= 0.99;
    }

    /**
     * Check if potentiometer is at minimum position.
     * @return true if at min
     */
    public boolean isAtMin() {
        return getNormalizedPosition() <= 0.01;
    }
}
