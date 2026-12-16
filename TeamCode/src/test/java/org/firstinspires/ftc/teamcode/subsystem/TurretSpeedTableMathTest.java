package org.firstinspires.ftc.teamcode.subsystem;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

public class TurretSpeedTableMathTest {
    private static final double EPS = 1e-9;

    /** 0.02 死区不转；0.04 → 左 20 右 16；0.08 → 左 60 右 50。 */
    private static TurretSpeedTable sample() {
        return new TurretSpeedTable(
                new double[] {0.08, 0.02, 0.04},
                new double[] {60.0, 0.0, 20.0},
                new double[] {50.0, 0.0, 16.0});
    }

    @Test
    public void rowsAreSortedByOffset() {
        TurretSpeedTable table = sample();
        assertEquals(3, table.size());
        assertEquals(0.02, table.offsetAt(0), EPS);
        assertEquals(0.04, table.offsetAt(1), EPS);
        assertEquals(60.0, table.leftAt(2), EPS);
        assertEquals(50.0, table.rightAt(2), EPS);
    }

    @Test
    public void exactRowsAndSigns() {
        TurretSpeedTable table = sample();
        assertEquals(20.0, table.degPerSec(0.04), EPS);
        assertEquals(-16.0, table.degPerSec(-0.04), EPS);
        assertEquals(0.0, table.degPerSec(0.0), EPS);
        assertEquals(0.0, table.degPerSec(Double.NaN), EPS);
    }

    @Test
    public void interpolatesBetweenRowsAndFromZero() {
        TurretSpeedTable table = sample();
        assertEquals(40.0, table.degPerSec(0.06), EPS);     // 20 和 60 中间
        assertEquals(-33.0, table.degPerSec(-0.06), EPS);   // 16 和 50 中间
        assertEquals(10.0, table.degPerSec(0.03), EPS);     // 死区 0 到 20 中间
        assertEquals(0.0, table.degPerSec(0.01), EPS);      // 0 到 0（死区）
    }

    @Test
    public void beyondTheLastRowStaysFlat() {
        assertEquals(60.0, sample().degPerSec(0.3), EPS);
        assertEquals(-50.0, sample().degPerSec(-0.3), EPS);
    }

    @Test
    public void fallsBackToLinearWithoutATable() {
        assertEquals(30.0, TurretSpeedTable.degPerSec(null, 0.06, 500.0, 0.02), EPS);
        assertEquals(0.0, TurretSpeedTable.degPerSec(null, 0.01, 500.0, 0.02), EPS);
        assertEquals(40.0, TurretSpeedTable.degPerSec(sample(), 0.06, 500.0, 0.02), EPS);
    }

    @Test
    public void formatAndParseRoundTrip() {
        TurretSpeedTable back = TurretSpeedTable.parse(sample().format());
        assertEquals(3, back.size());
        assertEquals(40.0, back.degPerSec(0.06), 1e-6);
        assertEquals(-33.0, back.degPerSec(-0.06), 1e-6);
    }

    @Test
    public void parseSkipsCommentsAndBadLinesAndRejectsEmpty() {
        TurretSpeedTable table = TurretSpeedTable.parse("# 注释\n\n0.05, 30, 25\nabc,1,2\n0.1,1\n");
        assertEquals(1, table.size());
        assertEquals(30.0, table.degPerSec(0.05), EPS);
        assertNull(TurretSpeedTable.parse("# 只有注释\n"));
        assertNull(TurretSpeedTable.parse(null));
    }

    @Test
    public void parsesTheSemicolonSeparatedDefaultInConstants() {
        TurretSpeedTable table = TurretSpeedTable.parse(
                org.firstinspires.ftc.teamcode.utils.Constants.TURRET_SPEED_TABLE_DEFAULT);
        assertEquals(11, table.size());
        assertEquals(69.93, table.degPerSec(0.10), EPS);
        assertEquals(-150.29, table.degPerSec(-0.20), EPS);
        assertEquals(153.89, table.degPerSec(0.9), EPS);   // 比最大档还大：按最大档
    }

    @Test
    public void trackerUsesTheTable() {
        TurretTracker turret = new TurretTracker();
        turret.config.speedTable = sample();
        turret.markHomedHere();

        turret.update(0.06, 1.0, false);   // 40 度/秒 × 1 秒
        assertEquals(40.0, turret.getAngleDeg(), EPS);
        turret.update(-0.04, 0.5, false);  // -16 × 0.5
        assertEquals(32.0, turret.getAngleDeg(), EPS);
    }
}
