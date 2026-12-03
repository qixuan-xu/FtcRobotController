package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.assertArrayEquals;

import org.junit.Test;

/** Verifies that driver shaping and autonomous output use deliberately separate paths. */
public class DriveControlPathTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void rawDriveBypassesDeadzoneCurveAndSlewLimiter() {
        TeleOpController controller = new TeleOpController(0.2, 2.0);

        double[] powers = controller.updateRaw(0.5, 0.0, 0.0);

        assertArrayEquals(new double[]{0.5, 0.5, 0.5, 0.5}, powers, EPSILON);
    }

    @Test
    public void teleOpDriveStillAppliesConfiguredInputCurve() {
        TeleOpController controller = new TeleOpController(0.2, 2.0);
        controller.setSlewEnabled(false);

        // Deadzone rescales 0.5 to 0.375; the square curve then produces 0.140625.
        double[] powers = controller.update(0.5, 0.0, 0.0);

        assertArrayEquals(
                new double[]{0.140625, 0.140625, 0.140625, 0.140625},
                powers,
                EPSILON);
    }

    @Test
    public void automaticTurnBypassesDriverDeadzoneWhileTranslationIsShaped() {
        TeleOpController controller = new TeleOpController(0.2, 2.0);
        controller.setSlewEnabled(false);

        double[] powers = controller.updateWithTurnPower(0.5, 0.0, 0.1);

        assertArrayEquals(
                new double[]{0.040625, 0.240625, 0.040625, 0.240625},
                powers,
                EPSILON);
    }

    @Test
    public void fieldCentricCurveIsAppliedBeforeCoordinateRotation() {
        TeleOpController controller = new TeleOpController(0.0, 2.0);
        controller.setSlewEnabled(false);

        double[] powers = controller.updateFieldCentric(
                0.5, 0.0, 0.0, Math.toRadians(45.0));

        double axis = 0.25 / Math.sqrt(2.0);
        assertArrayEquals(
                new double[]{2.0 * axis, 0.0, 0.0, 2.0 * axis},
                powers,
                EPSILON);
    }
}
