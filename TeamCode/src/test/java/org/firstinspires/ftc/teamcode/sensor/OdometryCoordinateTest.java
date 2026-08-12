package org.firstinspires.ftc.teamcode.sensor;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class OdometryCoordinateTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void rightPodMotionIncreasesY() {
        MutableTicks left = new MutableTicks();
        MutableTicks right = new MutableTicks();
        MutableTicks back = new MutableTicks();
        Odometry odometry = odometry(left, right, back, 1.0);

        back.value = 3;
        odometry.updatePosition();

        assertEquals(0.0, odometry.getX(), EPSILON);
        assertEquals(3.0, odometry.getY(), EPSILON);
    }

    @Test
    public void forwardAtPositiveNinetyDegreesMovesTowardFieldNegativeY() {
        MutableTicks left = new MutableTicks();
        MutableTicks right = new MutableTicks();
        MutableTicks back = new MutableTicks();
        Odometry odometry = odometry(left, right, back, 1.0);
        odometry.setPosition(0.0, 0.0, Math.toRadians(90.0));

        left.value = 2;
        right.value = 2;
        odometry.updatePosition();

        assertEquals(0.0, odometry.getX(), EPSILON);
        assertEquals(-2.0, odometry.getY(), EPSILON);
    }

    @Test
    public void perpendicularPodRotationIsRemovedFromTranslation() {
        double oldTrackWidth = Constants.TRACK_WIDTH;
        double oldLateralOffset = Constants.LATERAL_OFFSET;
        try {
            Constants.TRACK_WIDTH = 10.0;
            Constants.LATERAL_OFFSET = -2.0;

            MutableTicks left = new MutableTicks();
            MutableTicks right = new MutableTicks();
            MutableTicks back = new MutableTicks();
            Odometry odometry = odometry(left, right, back, 0.1);

            // Pure +0.2 rad CCW rotation: the pod two inches behind the center
            // travels 0.4 inches toward robot-right without chassis translation.
            left.value = -10;
            right.value = 10;
            back.value = 4;
            odometry.updatePosition();

            assertEquals(0.0, odometry.getX(), EPSILON);
            assertEquals(0.0, odometry.getY(), EPSILON);
            assertTrue(odometry.getHeading() > 0.0);
        } finally {
            Constants.TRACK_WIDTH = oldTrackWidth;
            Constants.LATERAL_OFFSET = oldLateralOffset;
        }
    }

    private static Odometry odometry(
            MutableTicks left, MutableTicks right, MutableTicks back, double inchesPerTick) {
        return new Odometry(
                new Encoder(left, inchesPerTick),
                new Encoder(right, inchesPerTick),
                new Encoder(back, inchesPerTick));
    }

    private static final class MutableTicks implements Encoder.TickSource {
        int value;

        @Override
        public int getTicks() {
            return value;
        }
    }
}
