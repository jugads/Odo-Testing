package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;

public class TidalLockTest {

    private TidalLock tidalLock;

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        tidalLock = new TidalLock();
    }

    @Test
    void constructorCreatesInstance() {
        assertNotNull(tidalLock);
    }

    @Test
    void getOutputReturnsZeroWhenAtTargetWithNoVelocity() {
        double output = tidalLock.getOutput(45.0, 45.0, 0.0);
        assertEquals(0.0, output, 0.01);
    }

    @Test
    void getOutputReturnsPositiveWhenBelowTarget() {
        double output = tidalLock.getOutput(0.0, 10.0, 0.0);
        assertTrue(output > 0, "Output should be positive when robot angle is below target");
    }

    @Test
    void getOutputReturnsNegativeWhenAboveTarget() {
        double output = tidalLock.getOutput(10.0, 0.0, 0.0);
        assertTrue(output < 0, "Output should be negative when robot angle is above target");
    }

    @Test
    void getOutputAddsVelocityMultiplier() {
        // Use fresh instances to avoid integral accumulation between calls
        TidalLock tidalLock1 = new TidalLock();
        TidalLock tidalLock2 = new TidalLock();

        double outputWithoutVelocity = tidalLock1.getOutput(0.0, 10.0, 0.0);
        double outputWithVelocity = tidalLock2.getOutput(0.0, 10.0, 5.0);

        double velocityContribution = 5.0 * 0.1; // dy * kVELOCITY_MULTIPLIER
        assertEquals(outputWithoutVelocity + velocityContribution, outputWithVelocity, 0.01);
    }

    @Test
    void getOutputScalesWithVelocity() {
        // Use fresh instances to avoid integral accumulation
        TidalLock tidalLock1 = new TidalLock();
        TidalLock tidalLock2 = new TidalLock();

        double outputSmallVelocity = tidalLock1.getOutput(45.0, 45.0, 1.0);
        double outputLargeVelocity = tidalLock2.getOutput(45.0, 45.0, 10.0);

        assertTrue(outputLargeVelocity > outputSmallVelocity,
            "Larger velocity should produce larger output");
    }

    @Test
    void getOutputNegativeVelocityDecreasesOutput() {
        // Use fresh instances to avoid integral accumulation
        TidalLock tidalLock1 = new TidalLock();
        TidalLock tidalLock2 = new TidalLock();

        double outputNoVelocity = tidalLock1.getOutput(45.0, 45.0, 0.0);
        double outputNegativeVelocity = tidalLock2.getOutput(45.0, 45.0, -5.0);

        assertTrue(outputNegativeVelocity < outputNoVelocity,
            "Negative velocity should decrease output");
    }

    @Test
    void velocityContributionIsLinear() {
        TidalLock t1 = new TidalLock();
        TidalLock t2 = new TidalLock();

        // At setpoint, output should only be from velocity term
        double output1 = t1.getOutput(0.0, 0.0, 10.0);
        double output2 = t2.getOutput(0.0, 0.0, 20.0);

        // Velocity contribution: dy * 0.1
        assertEquals(1.0, output1, 0.01); // 10 * 0.1 = 1.0
        assertEquals(2.0, output2, 0.01); // 20 * 0.1 = 2.0
    }
}
