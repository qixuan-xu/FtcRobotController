package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class StrafeCalibrationTest {
    @Test
    public void suggestionScalesTheCurrentMultiplierByTheShortfall() {
        // Strafed 17" where forward went 20" with no compensation → 20/17.
        assertEquals(20.0 / 17.0, StrafeCalibration.suggestMultiplier(1.0, 20.0, 17.0), 1e-9);
        // Already compensated at 1.1 but still a little short → 1.1 × 20/19.
        assertEquals(1.1 * 20.0 / 19.0, StrafeCalibration.suggestMultiplier(1.1, 20.0, 19.0), 1e-9);
    }

    @Test
    public void noSuggestionUntilBothTestsHaveRun() {
        assertTrue(Double.isNaN(StrafeCalibration.suggestMultiplier(1.0, Double.NaN, 17.0)));
        assertTrue(Double.isNaN(StrafeCalibration.suggestMultiplier(1.0, 20.0, 0.0)));
    }
}
