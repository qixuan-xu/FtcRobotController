package org.firstinspires.ftc.teamcode.hardware;

import static org.junit.Assert.assertArrayEquals;

import org.junit.Test;

/** Cross-layer sign checks for the drivetrain's documented coordinate convention. */
public class DriveMathTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void robotRelativeAxesProduceExpectedWheelDirections() {
        assertArrayEquals(
                "positive forward must drive all wheels forward",
                new double[]{0.5, 0.5, 0.5, 0.5},
                DriveMath.mecanum(0.5, 0.0, 0.0),
                EPSILON);
        assertArrayEquals(
                "positive strafe must move right",
                new double[]{0.5, -0.5, -0.5, 0.5},
                DriveMath.mecanum(0.0, 0.5, 0.0),
                EPSILON);
        assertArrayEquals(
                "positive turn must rotate counter-clockwise",
                new double[]{-0.5, 0.5, -0.5, 0.5},
                DriveMath.mecanum(0.0, 0.0, 0.5),
                EPSILON);
    }

    @Test
    public void fieldForwardAtPositiveNinetyDegreesBecomesRobotRight() {
        double[] robot = DriveMath.rotateToRobotFrame(1.0, 0.0, Math.toRadians(90.0));

        assertArrayEquals(new double[]{0.0, 1.0}, robot, EPSILON);
    }

    @Test
    public void fieldRightAtPositiveNinetyDegreesBecomesRobotBackward() {
        double[] robot = DriveMath.rotateToRobotFrame(0.0, 1.0, Math.toRadians(90.0));

        assertArrayEquals(new double[]{-1.0, 0.0}, robot, EPSILON);
    }

    @Test
    public void fieldTransformMatchesFtcSampleEquationAtArbitraryHeading() {
        double forward = 0.6;
        double right = -0.8;
        double heading = Math.toRadians(37.0);

        double[] actual = DriveMath.rotateToRobotFrame(forward, right, heading);
        double expectedForward = forward * Math.cos(heading) - right * Math.sin(heading);
        double expectedRight = right * Math.cos(heading) + forward * Math.sin(heading);

        assertArrayEquals(new double[]{expectedForward, expectedRight}, actual, EPSILON);
    }
}
