package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.NetworkTableInstance;

public class LimelightHelpersTest {

    private static final String LIMELIGHT_NAME = "limelight-test";

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        NetworkTableInstance.getDefault().startLocal();
    }

    @Test
    void toPose3DConvertsArrayCorrectly() {
        double[] poseArray = {1.0, 2.0, 3.0, 0.0, 0.0, 45.0};
        Pose3d pose = LimelightHelpers.toPose3D(poseArray);

        assertEquals(1.0, pose.getX(), 0.001);
        assertEquals(2.0, pose.getY(), 0.001);
        assertEquals(3.0, pose.getZ(), 0.001);
    }

    @Test
    void toPose3DReturnsZeroPoseForEmptyArray() {
        double[] emptyArray = {};
        Pose3d pose = LimelightHelpers.toPose3D(emptyArray);

        assertEquals(0.0, pose.getX(), 0.001);
        assertEquals(0.0, pose.getY(), 0.001);
        assertEquals(0.0, pose.getZ(), 0.001);
    }

    @Test
    void toPose2DConvertsArrayCorrectly() {
        // toPose2D expects 6-element array: [x, y, z, roll, pitch, yaw]
        double[] poseArray = {1.0, 2.0, 0.0, 0.0, 0.0, 45.0};
        Pose2d pose = LimelightHelpers.toPose2D(poseArray);

        assertEquals(1.0, pose.getX(), 0.001);
        assertEquals(2.0, pose.getY(), 0.001);
        assertEquals(45.0, pose.getRotation().getDegrees(), 0.001);
    }

    @Test
    void toPose2DReturnsZeroPoseForEmptyArray() {
        double[] emptyArray = {};
        Pose2d pose = LimelightHelpers.toPose2D(emptyArray);

        assertEquals(0.0, pose.getX(), 0.001);
        assertEquals(0.0, pose.getY(), 0.001);
    }

    @Test
    void pose3dToArrayConvertsCorrectly() {
        Pose3d pose = new Pose3d(1.0, 2.0, 3.0, new Rotation3d(0, 0, Math.toRadians(45)));
        double[] array = LimelightHelpers.pose3dToArray(pose);

        assertEquals(6, array.length);
        assertEquals(1.0, array[0], 0.001);
        assertEquals(2.0, array[1], 0.001);
        assertEquals(3.0, array[2], 0.001);
    }

    @Test
    void pose2dToArrayConvertsCorrectly() {
        Pose2d pose = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(45));
        double[] array = LimelightHelpers.pose2dToArray(pose);

        // pose2dToArray returns 6-element array: [x, y, z, roll, pitch, yaw]
        assertEquals(6, array.length);
        assertEquals(1.0, array[0], 0.001);
        assertEquals(2.0, array[1], 0.001);
        assertEquals(45.0, array[5], 0.001);
    }

    @Test
    void getTVReturnsFalseWhenNoTarget() {
        assertFalse(LimelightHelpers.getTV(LIMELIGHT_NAME));
    }

    @Test
    void getTVReturnsTrueWhenTargetPresent() {
        NetworkTableInstance.getDefault()
            .getTable(LIMELIGHT_NAME)
            .getEntry("tv")
            .setDouble(1.0);

        assertTrue(LimelightHelpers.getTV(LIMELIGHT_NAME));
    }

    @Test
    void getTXReturnsDefaultWhenNoData() {
        assertEquals(0.0, LimelightHelpers.getTX(LIMELIGHT_NAME), 0.001);
    }

    @Test
    void getTYReturnsDefaultWhenNoData() {
        assertEquals(0.0, LimelightHelpers.getTY(LIMELIGHT_NAME), 0.001);
    }

    @Test
    void getTAReturnsDefaultWhenNoData() {
        assertEquals(0.0, LimelightHelpers.getTA(LIMELIGHT_NAME), 0.001);
    }

    @Test
    void getLatencyPipelineReturnsDefaultWhenNoData() {
        assertEquals(0.0, LimelightHelpers.getLatency_Pipeline(LIMELIGHT_NAME), 0.001);
    }

    @Test
    void getLatencyCaptureReturnsDefaultWhenNoData() {
        assertEquals(0.0, LimelightHelpers.getLatency_Capture(LIMELIGHT_NAME), 0.001);
    }

    @Test
    void getCurrentPipelineIndexReturnsDefaultWhenNoData() {
        assertEquals(0.0, LimelightHelpers.getCurrentPipelineIndex(LIMELIGHT_NAME), 0.001);
    }

    @Test
    void setPipelineIndexDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setPipelineIndex(LIMELIGHT_NAME, 1));
    }

    @Test
    void setLEDModePipelineControlDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setLEDMode_PipelineControl(LIMELIGHT_NAME));
    }

    @Test
    void setLEDModeForceOffDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setLEDMode_ForceOff(LIMELIGHT_NAME));
    }

    @Test
    void setLEDModeForceOnDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setLEDMode_ForceOn(LIMELIGHT_NAME));
    }

    @Test
    void setLEDModeForceBlinkDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setLEDMode_ForceBlink(LIMELIGHT_NAME));
    }

    @Test
    void setStreamModeStandardDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setStreamMode_Standard(LIMELIGHT_NAME));
    }

    @Test
    void setStreamModePiPMainDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setStreamMode_PiPMain(LIMELIGHT_NAME));
    }

    @Test
    void setStreamModePiPSecondaryDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setStreamMode_PiPSecondary(LIMELIGHT_NAME));
    }

    @Test
    void setPriorityTagIDDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.setPriorityTagID(LIMELIGHT_NAME, 1));
    }

    @Test
    void getBotPose3dReturnsValidPose() {
        Pose3d pose = LimelightHelpers.getBotPose3d(LIMELIGHT_NAME);
        assertNotNull(pose);
    }

    @Test
    void getBotPose2dReturnsValidPose() {
        Pose2d pose = LimelightHelpers.getBotPose2d(LIMELIGHT_NAME);
        assertNotNull(pose);
    }

    @Test
    void getBotPose2dWpiBlueReturnsValidPose() {
        Pose2d pose = LimelightHelpers.getBotPose2d_wpiBlue(LIMELIGHT_NAME);
        assertNotNull(pose);
    }

    @Test
    void getBotPose2dWpiRedReturnsValidPose() {
        Pose2d pose = LimelightHelpers.getBotPose2d_wpiRed(LIMELIGHT_NAME);
        assertNotNull(pose);
    }

    @Test
    void getTargetCountReturnsDefaultWhenNoData() {
        assertEquals(0, LimelightHelpers.getTargetCount(LIMELIGHT_NAME));
    }

    @Test
    void getJSONDumpReturnsEmptyStringWhenNoData() {
        String json = LimelightHelpers.getJSONDump(LIMELIGHT_NAME);
        assertEquals("", json);
    }

    @Test
    void rawFiducialConstructorSetsValues() {
        LimelightHelpers.RawFiducial fiducial = new LimelightHelpers.RawFiducial(
            1, 10.5, 5.0, 100.0, 0.5, 0.1, 0.2);

        assertEquals(1, fiducial.id);
        assertEquals(10.5, fiducial.txnc, 0.001);
        assertEquals(5.0, fiducial.tync, 0.001);
        assertEquals(100.0, fiducial.ta, 0.001);
        assertEquals(0.5, fiducial.distToCamera, 0.001);
        assertEquals(0.1, fiducial.distToRobot, 0.001);
        assertEquals(0.2, fiducial.ambiguity, 0.001);
    }

    @Test
    void poseEstimateDefaultConstructorCreatesValidInstance() {
        LimelightHelpers.PoseEstimate estimate = new LimelightHelpers.PoseEstimate();
        assertNotNull(estimate);
        assertNotNull(estimate.pose);
    }

    @Test
    void limelightResultsDefaultConstructorCreatesValidInstance() {
        LimelightHelpers.LimelightResults results = new LimelightHelpers.LimelightResults();
        assertNotNull(results);
    }

    @Test
    void limelightResultsGetBotPose2dReturnsValidPose() {
        LimelightHelpers.LimelightResults results = new LimelightHelpers.LimelightResults();
        Pose2d pose = results.getBotPose2d();
        assertNotNull(pose);
    }

    @Test
    void imuDataDefaultConstructorCreatesValidInstance() {
        LimelightHelpers.IMUData imuData = new LimelightHelpers.IMUData();
        assertNotNull(imuData);
    }

    @Test
    void imuDataArrayConstructorCreatesValidInstance() {
        double[] data = new double[20];
        LimelightHelpers.IMUData imuData = new LimelightHelpers.IMUData(data);
        assertNotNull(imuData);
    }

    @Test
    void flushDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.Flush());
    }

    @Test
    void setCropWindowDoesNotThrow() {
        assertDoesNotThrow(() ->
            LimelightHelpers.setCropWindow(LIMELIGHT_NAME, -1, 1, -1, 1));
    }

    @Test
    void setCameraPoseRobotSpaceDoesNotThrow() {
        assertDoesNotThrow(() ->
            LimelightHelpers.setCameraPose_RobotSpace(
                LIMELIGHT_NAME, 0, 0, 0, 0, 0, 0));
    }

    @Test
    void setRobotOrientationDoesNotThrow() {
        assertDoesNotThrow(() ->
            LimelightHelpers.SetRobotOrientation(
                LIMELIGHT_NAME, 0, 0, 0, 0, 0, 0));
    }

    @Test
    void takeSnapshotDoesNotThrow() {
        assertDoesNotThrow(() -> LimelightHelpers.takeSnapshot(LIMELIGHT_NAME, "test"));
    }

    @Test
    void validPoseEstimateReturnsFalseForNullEstimate() {
        assertFalse(LimelightHelpers.validPoseEstimate(null));
    }

    @Test
    void validPoseEstimateReturnsFalseForZeroTagCount() {
        LimelightHelpers.PoseEstimate estimate = new LimelightHelpers.PoseEstimate();
        estimate.tagCount = 0;
        assertFalse(LimelightHelpers.validPoseEstimate(estimate));
    }

    @Test
    void limelightTargetRetroDefaultConstructor() {
        LimelightHelpers.LimelightTarget_Retro target =
            new LimelightHelpers.LimelightTarget_Retro();
        assertNotNull(target);
    }

    @Test
    void limelightTargetFiducialDefaultConstructor() {
        LimelightHelpers.LimelightTarget_Fiducial target =
            new LimelightHelpers.LimelightTarget_Fiducial();
        assertNotNull(target);
    }

    @Test
    void limelightTargetBarcodeDefaultConstructor() {
        LimelightHelpers.LimelightTarget_Barcode target =
            new LimelightHelpers.LimelightTarget_Barcode();
        assertNotNull(target);
    }

    @Test
    void limelightTargetClassifierDefaultConstructor() {
        LimelightHelpers.LimelightTarget_Classifier target =
            new LimelightHelpers.LimelightTarget_Classifier();
        assertNotNull(target);
    }

    @Test
    void limelightTargetDetectorDefaultConstructor() {
        LimelightHelpers.LimelightTarget_Detector target =
            new LimelightHelpers.LimelightTarget_Detector();
        assertNotNull(target);
    }

    @Test
    void ledModeEnumHasCorrectValues() {
        assertEquals(0, LimelightHelpers.LEDMode.PIPELINE_CONTROL.value);
        assertEquals(1, LimelightHelpers.LEDMode.FORCE_OFF.value);
        assertEquals(2, LimelightHelpers.LEDMode.FORCE_BLINK.value);
        assertEquals(3, LimelightHelpers.LEDMode.FORCE_ON.value);
    }

    @Test
    void streamModeEnumHasCorrectValues() {
        assertEquals(0, LimelightHelpers.StreamMode.STANDARD.value);
        assertEquals(1, LimelightHelpers.StreamMode.PIP_MAIN.value);
        assertEquals(2, LimelightHelpers.StreamMode.PIP_SECONDARY.value);
    }

    @Test
    void setLEDModeWithEnumDoesNotThrow() {
        assertDoesNotThrow(() ->
            LimelightHelpers.setLEDMode(LIMELIGHT_NAME, LimelightHelpers.LEDMode.FORCE_ON));
    }

    @Test
    void setStreamModeWithEnumDoesNotThrow() {
        assertDoesNotThrow(() ->
            LimelightHelpers.setStreamMode(LIMELIGHT_NAME, LimelightHelpers.StreamMode.PIP_MAIN));
    }
}
