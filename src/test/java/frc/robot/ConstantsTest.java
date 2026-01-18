package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Translation2d;

public class ConstantsTest {

    @Test
    void visionConstantsHaveExpectedValues() {
        assertEquals("limelight-intake", Constants.VisionConstants.kAPRILTAG_LL_NAME);

        Translation2d blueHub = Constants.VisionConstants.kBLUEHUBPOSE;
        assertEquals(4.634, blueHub.getX(), 0.001);
        assertEquals(4.029, blueHub.getY(), 0.001);

        Translation2d redHub = Constants.VisionConstants.kREDHUBPOSE;
        assertEquals(11.919, redHub.getX(), 0.001);
        assertEquals(4.029, redHub.getY(), 0.001);
    }

    @Test
    void tidalLockConstantsHaveExpectedValues() {
        assertEquals(0.15, Constants.TidalLockConstants.kP, 0.001);
        assertEquals(0.1, Constants.TidalLockConstants.kI, 0.001);
        assertEquals(0.0, Constants.TidalLockConstants.kD, 0.001);
        assertEquals(0.1, Constants.TidalLockConstants.kVELOCITY_MULTIPLIER, 0.001);
    }

    @Test
    void drivetrainConstantsAutopilotIsNotNull() {
        assertNotNull(Constants.DrivetrainConstants.kAutopilot);
    }

    @Test
    void drivetrainConstantsTargetIsNotNull() {
        assertNotNull(Constants.DrivetrainConstants.kTARGET);
    }
}
