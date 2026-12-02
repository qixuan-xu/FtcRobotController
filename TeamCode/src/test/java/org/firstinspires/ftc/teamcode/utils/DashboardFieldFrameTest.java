package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** FTC Dashboard draws +Y to the left; the project frame has +Y to the right. */
public class DashboardFieldFrameTest {
    @Test
    public void robotRightIsDrawnOnTheDashboardsRightSide() {
        assertEquals(-24.0, DashboardField.toCanvasY(24.0), 1e-9);
        assertEquals(10.0, DashboardField.toCanvasY(-10.0), 1e-9);
    }
}
