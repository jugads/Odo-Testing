package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import frc.robot.DashboardManager;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.PoseEstimate;
import frc.robot.LimelightHelpers.RawFiducial;

import java.util.EnumSet;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Event-driven subscriber for Limelight NetworkTable data.
 * Uses NetworkTable listeners instead of polling for improved performance.
 * All data access is thread-safe via AtomicReference.
 *
 * Uses MegaTag2 (botpose_orb_wpiblue) for pose estimation which requires
 * robot orientation to be uploaded via uploadGyro() or uploadRobotOrientation().
 */
public class LimelightSubscriber {

    private final String name;
    private final NetworkTable table;
    private final NetworkTableInstance ntInstance;
    private final DashboardManager dashboard;

    // Atomic storage for thread-safe access from listener callbacks
    private final AtomicReference<Double> tx = new AtomicReference<>(0.0);
    private final AtomicReference<Double> ty = new AtomicReference<>(0.0);
    private final AtomicBoolean hasTarget = new AtomicBoolean(false);
    private final AtomicReference<PoseEstimate> poseEstimate = new AtomicReference<>(new PoseEstimate());
    private final AtomicReference<double[]> rawPoseData = new AtomicReference<>(new double[0]);
    private final AtomicReference<Double> lastUploadedGyroYaw = new AtomicReference<>(0.0);

    // Subscribers for each topic
    private final DoubleSubscriber txSubscriber;
    private final DoubleSubscriber tySubscriber;
    private final DoubleSubscriber tvSubscriber;
    private final DoubleArraySubscriber botposeSubscriber;

    // Listener handles for cleanup
    private int txListenerHandle;
    private int tyListenerHandle;
    private int tvListenerHandle;
    private int botposeListenerHandle;

    /**
     * Creates a new LimelightSubscriber for the specified Limelight.
     * Subscribes to MegaTag2 pose data (botpose_orb_wpiblue) which requires
     * robot orientation to be uploaded for accurate localization.
     *
     * @param limelightName The name of the Limelight (e.g., "limelight-intake")
     */
    public LimelightSubscriber(String limelightName) {
        this.name = limelightName;
        this.ntInstance = NetworkTableInstance.getDefault();
        this.table = ntInstance.getTable(limelightName);
        this.dashboard = DashboardManager.getInstance();

        // Create subscribers with appropriate options
        // SendAll ensures we get all updates, not just periodic ones
        txSubscriber = table.getDoubleTopic("tx").subscribe(0.0,
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        tySubscriber = table.getDoubleTopic("ty").subscribe(0.0,
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        tvSubscriber = table.getDoubleTopic("tv").subscribe(0.0,
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        // Use MegaTag2 (orb) instead of MegaTag1 for better accuracy with gyro fusion
        botposeSubscriber = table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[0],
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));

        // Register listeners
        registerListeners();
    }

    private void registerListeners() {
        // Listen for both remote and local value changes
        // kValueRemote is for real robot operation (values from Limelight)
        // kValueLocal is needed for testing with startLocal()
        EnumSet<NetworkTableEvent.Kind> valueEvents = EnumSet.of(
            NetworkTableEvent.Kind.kValueRemote,
            NetworkTableEvent.Kind.kValueLocal
        );

        // TX listener
        txListenerHandle = ntInstance.addListener(
            txSubscriber,
            valueEvents,
            event -> {
                if (event.valueData != null) {
                    tx.set(event.valueData.value.getDouble());
                }
            }
        );

        // TY listener
        tyListenerHandle = ntInstance.addListener(
            tySubscriber,
            valueEvents,
            event -> {
                if (event.valueData != null) {
                    ty.set(event.valueData.value.getDouble());
                }
            }
        );

        // TV (target valid) listener
        tvListenerHandle = ntInstance.addListener(
            tvSubscriber,
            valueEvents,
            event -> {
                if (event.valueData != null) {
                    hasTarget.set(event.valueData.value.getDouble() == 1.0);
                }
            }
        );

        // Botpose listener - parses full MegaTag2 pose estimate
        botposeListenerHandle = ntInstance.addListener(
            botposeSubscriber,
            valueEvents,
            event -> {
                if (event.valueData != null) {
                    double[] poseData = event.valueData.value.getDoubleArray();
                    long serverTime = event.valueData.value.getServerTime();
                    rawPoseData.set(poseData);
                    PoseEstimate estimate = parsePoseEstimate(poseData, serverTime);
                    poseEstimate.set(estimate);
                }
            }
        );
    }

    /**
     * Parses raw botpose array data into a PoseEstimate object.
     */
    private PoseEstimate parsePoseEstimate(double[] poseData, long serverTime) {
        if (poseData == null || poseData.length < 11) {
            return new PoseEstimate();
        }

        // Parse pose from first 6 elements: x, y, z, roll, pitch, yaw
        Pose2d pose = new Pose2d(
            poseData[0],
            poseData[1],
            Rotation2d.fromDegrees(poseData[5])
        );

        // Extract metadata
        double latency = poseData[6];
        int tagCount = (int) poseData[7];
        double tagSpan = poseData[8];
        double avgTagDist = poseData[9];
        double avgTagArea = poseData[10];

        // Calculate timestamp
        double timestampSeconds = (serverTime / 1000000.0) - (latency / 1000.0);

        // Parse raw fiducials if present
        RawFiducial[] rawFiducials = new RawFiducial[0];
        if (poseData.length > 11 && tagCount > 0) {
            rawFiducials = parseRawFiducials(poseData, tagCount);
        }

        return new PoseEstimate(
            pose,
            timestampSeconds,
            latency,
            tagCount,
            tagSpan,
            avgTagDist,
            avgTagArea,
            rawFiducials,
            true // isMegaTag2 - using botpose_orb_wpiblue
        );
    }

    private RawFiducial[] parseRawFiducials(double[] poseData, int tagCount) {
        int valsPerFiducial = 7;
        int expectedTotalVals = 11 + (valsPerFiducial * tagCount);

        if (poseData.length < expectedTotalVals) {
            return new RawFiducial[0];
        }

        RawFiducial[] fiducials = new RawFiducial[tagCount];
        for (int i = 0; i < tagCount; i++) {
            int baseIndex = 11 + (i * valsPerFiducial);
            fiducials[i] = new RawFiducial(
                (int) poseData[baseIndex],      // id
                poseData[baseIndex + 1],        // txnc
                poseData[baseIndex + 2],        // tync
                poseData[baseIndex + 3],        // ta
                poseData[baseIndex + 4],        // distToCamera
                poseData[baseIndex + 5],        // distToRobot
                poseData[baseIndex + 6]         // ambiguity
            );
        }
        return fiducials;
    }

    /**
     * Uploads robot orientation to the Limelight for MegaTag2.
     * This is a write operation, not a subscription.
     *
     * @param yaw Robot yaw in degrees
     * @param yawRate Robot yaw rate in degrees per second
     * @param pitch Robot pitch in degrees
     * @param pitchRate Robot pitch rate in degrees per second
     * @param roll Robot roll in degrees
     * @param rollRate Robot roll rate in degrees per second
     */
    public void uploadRobotOrientation(double yaw, double yawRate, double pitch,
                                       double pitchRate, double roll, double rollRate) {
        lastUploadedGyroYaw.set(yaw);
        LimelightHelpers.SetRobotOrientation(name, yaw, yawRate, pitch, pitchRate, roll, rollRate);
    }

    /**
     * Simplified gyro upload using just yaw.
     */
    public void uploadGyro(double yawDegrees) {
        uploadRobotOrientation(yawDegrees, 0, 0, 0, 0, 0);
    }

    /**
     * Gets the last uploaded gyro yaw value.
     */
    public double getLastUploadedGyroYaw() {
        return lastUploadedGyroYaw.get();
    }

    /**
     * Gets the raw pose data array from MegaTag2.
     * Format: [x, y, z, roll, pitch, yaw, latency, tagCount, tagSpan, avgTagDist, avgTagArea, ...]
     */
    public double[] getRawPoseData() {
        return rawPoseData.get();
    }

    /**
     * Sets the Limelight throttle (update rate).
     */
    public void setThrottle(double throttle) {
        table.getEntry("throttle_set").setDouble(throttle);
    }

    // Thread-safe getters

    /**
     * @return Horizontal offset from crosshair to target in degrees
     */
    public double getTX() {
        return tx.get();
    }

    /**
     * @return Vertical offset from crosshair to target in degrees
     */
    public double getTY() {
        return ty.get();
    }

    /**
     * @return True if the Limelight sees a valid target
     */
    public boolean hasValidTarget() {
        return hasTarget.get();
    }

    /**
     * @return The latest pose estimate from MegaTag
     */
    public PoseEstimate getPoseEstimate() {
        return poseEstimate.get();
    }

    /**
     * @return True if the pose estimate has valid tag data
     */
    public boolean hasValidPoseEstimate() {
        PoseEstimate estimate = poseEstimate.get();
        return estimate != null && estimate.tagCount > 0;
    }

    /**
     * Gets the Limelight name.
     */
    public String getName() {
        return name;
    }

    /**
     * Publishes debug information to the dashboard for diagnosing pose estimation issues.
     * Call this periodically (e.g., in robotPeriodic) to see real-time debug data.
     *
     * @param gyroPose The current gyro/odometry-based pose from the drivetrain
     */
    public void publishDebugInfo(Pose2d gyroPose) {
        double[] rawData = rawPoseData.get();
        PoseEstimate estimate = poseEstimate.get();

        // Limelight raw data breakdown
        if (rawData != null && rawData.length >= 11) {
            dashboard.publishToSmartDashboard("LL/Raw X (m)", rawData[0]);
            dashboard.publishToSmartDashboard("LL/Raw Y (m)", rawData[1]);
            dashboard.publishToSmartDashboard("LL/Raw Z (m)", rawData[2]);
            dashboard.publishToSmartDashboard("LL/Raw Roll (deg)", rawData[3]);
            dashboard.publishToSmartDashboard("LL/Raw Pitch (deg)", rawData[4]);
            dashboard.publishToSmartDashboard("LL/Raw Yaw (deg)", rawData[5]);
            dashboard.publishToSmartDashboard("LL/Latency (ms)", rawData[6]);
            dashboard.publishToSmartDashboard("LL/Tag Count", rawData[7]);
            dashboard.publishToSmartDashboard("LL/Tag Span (m)", rawData[8]);
            dashboard.publishToSmartDashboard("LL/Avg Tag Dist (m)", rawData[9]);
            dashboard.publishToSmartDashboard("LL/Avg Tag Area", rawData[10]);
        }

        // Limelight targeting data
        dashboard.publishToSmartDashboard("LL/TX (deg)", tx.get());
        dashboard.publishToSmartDashboard("LL/TY (deg)", ty.get());
        dashboard.publishToSmartDashboard("LL/Has Target", hasTarget.get() ? 1.0 : 0.0);

        // Gyro data sent to Limelight
        dashboard.publishToSmartDashboard("LL/Uploaded Gyro Yaw (deg)", lastUploadedGyroYaw.get());

        // Gyro/Odometry pose
        dashboard.publishToSmartDashboard("Gyro/X (m)", gyroPose.getX());
        dashboard.publishToSmartDashboard("Gyro/Y (m)", gyroPose.getY());
        dashboard.publishToSmartDashboard("Gyro/Yaw (deg)", gyroPose.getRotation().getDegrees());

        // Comparison: Limelight vs Gyro
        if (estimate != null && estimate.tagCount > 0) {
            Pose2d llPose = estimate.pose;
            double xDiff = llPose.getX() - gyroPose.getX();
            double yDiff = llPose.getY() - gyroPose.getY();
            double yawDiff = llPose.getRotation().getDegrees() - gyroPose.getRotation().getDegrees();
            // Normalize yaw difference to -180 to 180
            while (yawDiff > 180) yawDiff -= 360;
            while (yawDiff < -180) yawDiff += 360;

            dashboard.publishToSmartDashboard("Diff/X (m)", xDiff);
            dashboard.publishToSmartDashboard("Diff/Y (m)", yDiff);
            dashboard.publishToSmartDashboard("Diff/Yaw (deg)", yawDiff);
            dashboard.publishToSmartDashboard("Diff/Distance (m)", Math.sqrt(xDiff * xDiff + yDiff * yDiff));
        }

        // Pose estimate validity
        dashboard.publishToSmartDashboard("LL/Valid Estimate", (estimate != null && estimate.tagCount > 0) ? 1.0 : 0.0);
        dashboard.publishToSmartDashboard("LL/Is MegaTag2", (estimate != null && estimate.isMegaTag2) ? 1.0 : 0.0);
    }

    /**
     * Closes all subscribers and removes listeners.
     * Should be called when the subscriber is no longer needed.
     */
    public void close() {
        ntInstance.removeListener(txListenerHandle);
        ntInstance.removeListener(tyListenerHandle);
        ntInstance.removeListener(tvListenerHandle);
        ntInstance.removeListener(botposeListenerHandle);

        txSubscriber.close();
        tySubscriber.close();
        tvSubscriber.close();
        botposeSubscriber.close();
    }
}
