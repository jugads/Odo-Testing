package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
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
 */
public class LimelightSubscriber {

    private final String name;
    private final NetworkTable table;
    private final NetworkTableInstance ntInstance;

    // Atomic storage for thread-safe access from listener callbacks
    private final AtomicReference<Double> tx = new AtomicReference<>(0.0);
    private final AtomicReference<Double> ty = new AtomicReference<>(0.0);
    private final AtomicBoolean hasTarget = new AtomicBoolean(false);
    private final AtomicReference<PoseEstimate> poseEstimate = new AtomicReference<>(new PoseEstimate());
    private final AtomicReference<double[]> robotOrientation = new AtomicReference<>(new double[6]);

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
     *
     * @param limelightName The name of the Limelight (e.g., "limelight-intake")
     */
    public LimelightSubscriber(String limelightName) {
        this.name = limelightName;
        this.ntInstance = NetworkTableInstance.getDefault();
        this.table = ntInstance.getTable(limelightName);

        // Create subscribers with appropriate options
        // SendAll ensures we get all updates, not just periodic ones
        txSubscriber = table.getDoubleTopic("tx").subscribe(0.0,
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        tySubscriber = table.getDoubleTopic("ty").subscribe(0.0,
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        tvSubscriber = table.getDoubleTopic("tv").subscribe(0.0,
            PubSubOption.sendAll(true), PubSubOption.keepDuplicates(true));
        botposeSubscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0],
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

        // Botpose listener - parses full pose estimate
        botposeListenerHandle = ntInstance.addListener(
            botposeSubscriber,
            valueEvents,
            event -> {
                if (event.valueData != null) {
                    double[] poseData = event.valueData.value.getDoubleArray();
                    long serverTime = event.valueData.value.getServerTime();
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
            false // isMegaTag2 - determined by which topic we're subscribed to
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
        double[] orientation = {yaw, yawRate, pitch, pitchRate, roll, rollRate};
        robotOrientation.set(orientation);
        LimelightHelpers.SetRobotOrientation(name, yaw, yawRate, pitch, pitchRate, roll, rollRate);
    }

    /**
     * Simplified gyro upload using just yaw.
     */
    public void uploadGyro(double yawDegrees) {
        uploadRobotOrientation(yawDegrees, 0, 0, 0, 0, 0);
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
