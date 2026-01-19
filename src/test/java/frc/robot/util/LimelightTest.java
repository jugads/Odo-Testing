package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.networktables.NetworkTableInstance;

public class LimelightTest {

    private Limelight limelight;
    private String limelightName;
    private NetworkTableInstance ntInstance;
    private static int testCounter = 0;

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        ntInstance = NetworkTableInstance.getDefault();
        ntInstance.startLocal();
        // Use unique name per test to avoid state pollution between tests
        limelightName = "limelight-test-" + (testCounter++);
        limelight = new Limelight(limelightName);
    }

    /**
     * Helper to set a value and wait for event processing.
     * NetworkTable listeners execute asynchronously, so we need to
     * flush and give the event thread time to process.
     */
    private void setValueAndWait(String key, double value) throws InterruptedException {
        ntInstance.getTable(limelightName).getEntry(key).setDouble(value);
        ntInstance.flush();
        // Give the listener thread time to process the event
        Thread.sleep(50);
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
    void isSeeingValidTargetReturnsTrueWhenTargetPresent() throws InterruptedException {
        setValueAndWait("tv", 1.0);
        assertTrue(limelight.isSeeingValidTarget());
    }

    @Test
    void getTXReturnsSetValue() throws InterruptedException {
        double expectedTx = 15.5;
        setValueAndWait("tx", expectedTx);
        assertEquals(expectedTx, limelight.getTX(), 0.001);
    }

    @Test
    void getTYReturnsSetValue() throws InterruptedException {
        double expectedTy = -8.3;
        setValueAndWait("ty", expectedTy);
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
