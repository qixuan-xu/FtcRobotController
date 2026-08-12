package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;

import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

public class PoseCoordinatesTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void projectRightBecomesPedroNegativeY() {
        Pose pose = PoseCoordinates.toPedro(12.0, 5.0, Math.toRadians(30.0));

        assertEquals(12.0, pose.getX(), EPSILON);
        assertEquals(-5.0, pose.getY(), EPSILON);
        assertEquals(Math.toRadians(30.0), pose.getHeading(), EPSILON);
    }

    @Test
    public void conversionRoundTrips() {
        Pose pedro = PoseCoordinates.toPedro(-4.0, 7.0, -1.2);
        assertArrayEquals(
                new double[]{-4.0, 7.0, -1.2},
                PoseCoordinates.fromPedro(pedro),
                EPSILON);
    }
}
