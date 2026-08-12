// Drives the robot using mecanum wheels. The math is based on the standard
// mecanum wheel equations, which are derived from the geometry of the wheels
// and their placement on the robot. The equations take into account the desired
// forward, strafe, and turn movements to calculate the power for each wheel.
// The resulting wheel powers are then normalized to ensure that they do not
// exceed the maximum allowed power, which is typically 1.0 for motor controllers.
// This allows for smooth and efficient control of the robot's movement in any direction.
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.utils.MathUtils;

public class DriveMath {

    /**
     * Converts a robot-relative chassis command into wheel powers.
     *
     * <p>The coordinate convention used throughout the drive code is:
     * <ul>
     *   <li>{@code forward > 0}: robot forward</li>
     *   <li>{@code strafe > 0}: robot right</li>
     *   <li>{@code turn > 0}: counter-clockwise (left turn)</li>
     * </ul>
     * Motor direction configuration is expected to make positive power move each wheel forward.
     *
     * @return normalized powers in FL, FR, RL, RR order
     */
    public static double[] mecanum(double forward, double strafe, double turn) {
        double frontLeft = forward + strafe - turn;
        double frontRight = forward - strafe + turn;
        double backLeft = forward - strafe - turn;
        double backRight = forward + strafe + turn;

        double max = MathUtils.normalize(frontLeft, frontRight, backLeft, backRight);

        frontLeft /= max;
        frontRight /= max;
        backLeft /= max;
        backRight /= max;

        return new double[]{frontLeft, frontRight, backLeft, backRight};
    }

    /**
     * Rotates a field-relative translation command into the robot frame.
     *
     * <p>Used for field-centric driving: the driver's stick is interpreted relative to
     * the field, then rotated by {@code -heading} so the wheels move the robot in the
     * intended field direction regardless of which way the robot is facing.
     *
     * @param fieldForward field-relative forward (+ away from driver)
     * @param fieldStrafe  field-relative strafe (+ right)
     * @param headingRad   robot heading in radians, CCW-positive
     * @return {@code [robotForward, robotStrafe]}
     */
    public static double[] rotateToRobotFrame(double fieldForward, double fieldStrafe, double headingRad) {
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double robotForward = fieldForward * cos - fieldStrafe * sin;
        double robotStrafe = fieldForward * sin + fieldStrafe * cos;
        return new double[]{robotForward, robotStrafe};
    }
}
