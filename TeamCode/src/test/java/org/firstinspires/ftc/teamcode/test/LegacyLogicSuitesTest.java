package org.firstinspires.ftc.teamcode.test;

import org.junit.Test;

/** Runs the original assertion-based suites as part of the normal Gradle test lifecycle. */
public class LegacyLogicSuitesTest {

    @Test
    public void logicSuite() {
        LogicTests.main(new String[0]);
    }

    @Test
    public void simulationSuite() {
        SimulationTests.main(new String[0]);
    }
}
