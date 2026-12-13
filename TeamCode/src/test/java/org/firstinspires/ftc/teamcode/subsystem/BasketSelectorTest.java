package org.firstinspires.ftc.teamcode.subsystem;

import org.junit.Test;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

public class BasketSelectorTest {
    private static final double NO_FLOOR = -1000.0;

    private static Set<String> allowed(String alliance) {
        return new HashSet<>(Arrays.asList(BasketSelector.clusterNames(alliance)));
    }

    @Test
    public void clusterNamesMatchTheSdkLibraryAndIgnoreCase() {
        assertArrayEquals(new String[]{"RED SCORING", "RED AUDIENCE"}, BasketSelector.clusterNames("red"));
        assertArrayEquals(new String[]{"BLUE SCORING", "BLUE AUDIENCE"}, BasketSelector.clusterNames(" Blue "));
    }

    @Test(expected = IllegalArgumentException.class)
    public void unknownAllianceIsRejected() {
        BasketSelector.clusterNames("GREEN");
    }

    @Test
    public void heightIsJustUpWhenTheCameraIsLevel() {
        assertEquals(7.0, BasketSelector.heightAboveCamera(100.0, 7.0, 0.0), 1e-9);
    }

    @Test
    public void tiltedCameraTurnsForwardDistanceIntoHeight() {
        // 仰 30°，目标在摄像头正前方 10 英寸、画面正中 → 世界里高 5 英寸。
        assertEquals(5.0, BasketSelector.heightAboveCamera(10.0, 0.0, 30.0), 1e-9);
        // 仰 60°，目标在画面上方 10 英寸 → cos60 × 10 = 5。
        assertEquals(5.0, BasketSelector.heightAboveCamera(0.0, 10.0, 60.0), 1e-9);
    }

    @Test
    public void otherAlliancesClustersAreNeverPicked() {
        String[] names = {"BLUE SCORING", "RED SCORING"};
        double[] heights = {40.0, 10.0};   // 对面的更高也不能选

        assertEquals(1, BasketSelector.pickBest(names, heights, allowed("RED"), NO_FLOOR));
        assertEquals(0, BasketSelector.pickBest(names, heights, allowed("BLUE"), NO_FLOOR));
    }

    @Test
    public void picksTheHigherOfTheOwnClusters() {
        String[] names = {"RED AUDIENCE", "RED SCORING"};

        assertEquals(1, BasketSelector.pickBest(names, new double[]{8.0, 20.0}, allowed("RED"), NO_FLOOR));
        assertEquals(0, BasketSelector.pickBest(names, new double[]{25.0, 20.0}, allowed("RED"), NO_FLOOR));
    }

    @Test
    public void tooLowIsNeverPickedEvenWhenItIsTheOnlyOne() {
        String[] names = {"RED AUDIENCE"};
        double[] heights = {3.0};

        assertEquals(-1, BasketSelector.pickBest(names, heights, allowed("RED"), 10.0));
        assertEquals(0, BasketSelector.pickBest(names, heights, allowed("RED"), NO_FLOOR));
    }

    @Test
    public void floorLeavesTheHighOneWhenBothAreVisible() {
        String[] names = {"RED AUDIENCE", "RED SCORING"};
        double[] heights = {3.0, 20.0};

        assertEquals(1, BasketSelector.pickBest(names, heights, allowed("RED"), 10.0));
    }

    @Test
    public void nothingVisibleOrNothingAllowedPicksNothing() {
        assertEquals(-1, BasketSelector.pickBest(new String[0], new double[0], allowed("RED"), NO_FLOOR));
        assertEquals(-1, BasketSelector.pickBest(
                new String[]{"BLUE SCORING"}, new double[]{10.0}, allowed("RED"), NO_FLOOR));
    }

    @Test
    public void namesAreMatchedIgnoringCase() {
        assertEquals(0, BasketSelector.pickBest(
                new String[]{"red scoring"}, new double[]{10.0}, allowed("RED"), NO_FLOOR));
    }
}
