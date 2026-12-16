package org.firstinspires.ftc.teamcode.pedroPathing;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class SharedPodDirectionTest {
    private boolean fl;
    private boolean rl;

    @Before
    public void save() {
        fl = Constants.FL_REVERSED;
        rl = Constants.RL_REVERSED;
    }

    @After
    public void restore() {
        Constants.FL_REVERSED = fl;
        Constants.RL_REVERSED = rl;
    }

    @Test
    public void podOnReversedDriveMotorIsDetected() {
        Constants.FL_REVERSED = true;
        Constants.RL_REVERSED = false;
        assertTrue(org.firstinspires.ftc.teamcode.pedroPathing.Constants.sharesReversedDriveMotor(Constants.FL_NAME));
        assertFalse(org.firstinspires.ftc.teamcode.pedroPathing.Constants.sharesReversedDriveMotor(Constants.RL_NAME));
    }

    @Test
    public void dedicatedPodPortIsNotAffected() {
        Constants.FL_REVERSED = true;
        assertFalse(org.firstinspires.ftc.teamcode.pedroPathing.Constants.sharesReversedDriveMotor("odoLeft"));
        assertFalse(org.firstinspires.ftc.teamcode.pedroPathing.Constants.sharesReversedDriveMotor(null));
    }
}
