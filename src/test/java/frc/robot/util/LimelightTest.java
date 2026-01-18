package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;

public class LimelightTest {

    private Limelight limelight;
    private String limelightName;
    private static int testCounter = 0;

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        NetworkTableInstance.getDefault().startLocal();
        // Use unique name per test to avoid state pollution between tests
        limelightName = "limelight-test-" + (testCounter++);
        limelight = new Limelight(limelightName);
    }

    @Test
    void constructorCreatesInstance() {
        assertNotNull(limelight);
    }

    @Test
    void getTXReturnsDefaultWhenNoData() {
        double tx = limelight.getTX();
        assertEquals(0.0, tx, 0.001);
    }

    @Test
    void getTYReturnsDefaultWhenNoData() {
        double ty = limelight.getTY();
        assertEquals(0.0, ty, 0.001);
    }

    @Test
    void isSeeingValidTargetReturnsFalseWhenNoTarget() {
        assertFalse(limelight.isSeeingValidTarget());
    }

    @Test
    void isSeeingValidTargetReturnsTrueWhenTargetPresent() {
        NetworkTableInstance.getDefault()
            .getTable(limelightName)
            .getEntry("tv")
            .setDouble(1.0);

        assertTrue(limelight.isSeeingValidTarget());
    }

    @Test
    void getTXReturnsSetValue() {
        double expectedTx = 15.5;
        NetworkTableInstance.getDefault()
            .getTable(limelightName)
            .getEntry("tx")
            .setDouble(expectedTx);

        assertEquals(expectedTx, limelight.getTX(), 0.001);
    }

    @Test
    void getTYReturnsSetValue() {
        double expectedTy = -8.3;
        NetworkTableInstance.getDefault()
            .getTable(limelightName)
            .getEntry("ty")
            .setDouble(expectedTy);

        assertEquals(expectedTy, limelight.getTY(), 0.001);
    }

    @Test
    void setThrottleSetsNetworkTableValue() {
        double throttle = 100.0;
        limelight.setThrottle(throttle);

        double setThrottle = NetworkTableInstance.getDefault()
            .getTable(limelightName)
            .getEntry("throttle_set")
            .getDouble(0.0);

        assertEquals(throttle, setThrottle, 0.001);
    }

    @Test
    void uploadGyroDoesNotThrow() {
        assertDoesNotThrow(() -> limelight.uploadGyro(45.0));
    }

    @Test
    void getLimelightPoseEstimateDataDoesNotThrow() {
        assertDoesNotThrow(() -> limelight.getLimelightPoseEstimateData());
    }
}
