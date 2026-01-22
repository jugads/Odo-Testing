package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;

public class TidalLockTest {

    private TidalLock tidalLock;

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        NetworkTableInstance.getDefault().startLocal();
        tidalLock = new TidalLock();
    }

    @Test
    void constructorCreatesInstance() {
        assertNotNull(tidalLock);
    }

    @Test
    void getOutputReturnsZeroWhenOnTargetWithNoVelocity() {
        // 0 degrees error = pointing at target
        double output = tidalLock.getOutput(0.0, 0.0);
        assertEquals(0.0, output, 0.001);
    }

    @Test
    void getOutputReturnsNegativeWhenTargetIsToTheLeft() {
        // Positive error = target is to the left (CCW), PID should return negative to correct
        double output = tidalLock.getOutput(10.0, 0.0);
        assertTrue(output < 0, "Output should be negative (CW) when target is to the left");
    }

    @Test
    void getOutputReturnsPositiveWhenTargetIsToTheRight() {
        // Negative error = target is to the right (CW), PID should return positive to correct
        double output = tidalLock.getOutput(-10.0, 0.0);
        assertTrue(output > 0, "Output should be positive (CCW) when target is to the right");
    }

    @Test
    void getOutputIsInRadiansPerSecond() {
        TidalLock t = new TidalLock();
        // With 10 degrees error and P=0.15, PID output = -1.5 deg/s
        // Velocity = 0, so total = -1.5 deg/s = -0.0262 rad/s
        double output = t.getOutput(10.0, 0.0);
        double expectedRadPerSec = Math.toRadians(-10.0 * 0.15);
        assertEquals(expectedRadPerSec, output, 0.01);
    }

    @Test
    void getOutputAddsVelocityCompensation() {
        TidalLock t1 = new TidalLock();
        TidalLock t2 = new TidalLock();

        double outputWithoutVelocity = t1.getOutput(10.0, 0.0);
        double outputWithVelocity = t2.getOutput(10.0, 5.0);

        // Velocity contribution: 5.0 * 0.1 = 0.5 deg/s, converted to rad/s
        double velocityContributionRad = Math.toRadians(5.0 * 0.1);
        assertEquals(outputWithoutVelocity + velocityContributionRad, outputWithVelocity, 0.01);
    }

    @Test
    void getOutputScalesWithVelocity() {
        TidalLock t1 = new TidalLock();
        TidalLock t2 = new TidalLock();

        // On target, output is purely from velocity term
        double outputSmallVelocity = t1.getOutput(0.0, 1.0);
        double outputLargeVelocity = t2.getOutput(0.0, 10.0);

        assertTrue(outputLargeVelocity > outputSmallVelocity,
            "Larger velocity should produce larger output");
    }

    @Test
    void getOutputNegativeVelocityDecreasesOutput() {
        TidalLock t1 = new TidalLock();
        TidalLock t2 = new TidalLock();

        double outputNoVelocity = t1.getOutput(0.0, 0.0);
        double outputNegativeVelocity = t2.getOutput(0.0, -5.0);

        assertTrue(outputNegativeVelocity < outputNoVelocity,
            "Negative velocity should decrease output");
    }

    @Test
    void velocityContributionIsLinear() {
        TidalLock t1 = new TidalLock();
        TidalLock t2 = new TidalLock();

        // On target (error=0), output should only be from velocity term
        double output1 = t1.getOutput(0.0, 10.0);
        double output2 = t2.getOutput(0.0, 20.0);

        // Velocity contribution: dy * 0.1, converted to rad/s
        assertEquals(Math.toRadians(1.0), output1, 0.001); // 10 * 0.1 = 1.0 deg/s
        assertEquals(Math.toRadians(2.0), output2, 0.001); // 20 * 0.1 = 2.0 deg/s
    }
}