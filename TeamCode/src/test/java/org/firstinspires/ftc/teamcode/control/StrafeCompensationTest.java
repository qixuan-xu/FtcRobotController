package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.hardware.DriveMath;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.After;
import org.junit.Test;

/** STRAFE_MULTIPLIER scales only the sideways part of every drive command. */
public class StrafeCompensationTest {
    private static final double EPSILON = 1e-9;
    private final double original = Constants.STRAFE_MULTIPLIER;

    @After
    public void restore() {
        Constants.STRAFE_MULTIPLIER = original;
    }

    @Test
    public void strafeIsScaledAndForwardAndTurnAreNot() {
        Constants.STRAFE_MULTIPLIER = 1.2;
        TeleOpController controller = new TeleOpController(0.0, 1.0);

        double[] powers = controller.updateRaw(0.3, 0.5, 0.1);

        assertArrayEquals(DriveMath.mecanum(0.3, 0.6, 0.1), powers, EPSILON);
    }

    @Test
    public void defaultMultiplierChangesNothing() {
        Constants.STRAFE_MULTIPLIER = 1.0;
        TeleOpController controller = new TeleOpController(0.0, 1.0);

        assertArrayEquals(DriveMath.mecanum(0.2, -0.4, 0.0),
                controller.updateRaw(0.2, -0.4, 0.0), EPSILON);
    }

    @Test
    public void insaneValuesFallBackToNoCompensation() {
        for (double bad : new double[]{0.0, -1.0, 5.0, Double.NaN}) {
            Constants.STRAFE_MULTIPLIER = bad;
            assertEquals(1.0, TeleOpController.strafeMultiplier(), EPSILON);
        }
    }
}
