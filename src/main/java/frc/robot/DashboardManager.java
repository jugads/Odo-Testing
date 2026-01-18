package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;

import java.util.HashMap;
import java.util.Map;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Centralized manager for all dashboard and NetworkTable publishing.
 * Provides a clean API for subsystems to register values for publishing.
 * Uses structured NT4 publishers for high-performance data transfer.
 */
public class DashboardManager {

    private static DashboardManager instance;

    private final NetworkTableInstance ntInstance;

    // Drive state publishers
    private final NetworkTable driveStateTable;
    private final StructPublisher<Pose2d> drivePosePublisher;
    private final StructPublisher<ChassisSpeeds> driveSpeedsPublisher;
    private final StructArrayPublisher<SwerveModuleState> driveModuleStatesPublisher;
    private final StructArrayPublisher<SwerveModuleState> driveModuleTargetsPublisher;
    private final StructArrayPublisher<SwerveModulePosition> driveModulePositionsPublisher;
    private final DoublePublisher driveTimestampPublisher;
    private final DoublePublisher driveOdometryFrequencyPublisher;

    // Field pose publishers
    private final NetworkTable poseTable;
    private final DoubleArrayPublisher fieldPosePublisher;
    private final StringPublisher fieldTypePublisher;

    // Custom pose publishers
    private final Map<String, StructPublisher<Pose2d>> customPosePublishers = new HashMap<>();
    private final Map<String, DoublePublisher> doublePublishers = new HashMap<>();

    // Registered suppliers for periodic updates
    private final Map<String, DoubleSupplier> doubleSuppliers = new HashMap<>();
    private final Map<String, Supplier<Pose2d>> poseSuppliers = new HashMap<>();

    // Mechanism2d for module visualization
    private final Mechanism2d[] moduleMechanisms = new Mechanism2d[4];
    private final MechanismLigament2d[] moduleSpeeds = new MechanismLigament2d[4];
    private final MechanismLigament2d[] moduleDirections = new MechanismLigament2d[4];

    private double maxSpeed = 4.5; // Default, can be configured
    private final double[] poseArray = new double[3];

    private DashboardManager() {
        ntInstance = NetworkTableInstance.getDefault();

        // Initialize drive state table and publishers
        driveStateTable = ntInstance.getTable("DriveState");
        drivePosePublisher = driveStateTable.getStructTopic("Pose", Pose2d.struct).publish();
        driveSpeedsPublisher = driveStateTable.getStructTopic("Speeds", ChassisSpeeds.struct).publish();
        driveModuleStatesPublisher = driveStateTable.getStructArrayTopic("ModuleStates", SwerveModuleState.struct).publish();
        driveModuleTargetsPublisher = driveStateTable.getStructArrayTopic("ModuleTargets", SwerveModuleState.struct).publish();
        driveModulePositionsPublisher = driveStateTable.getStructArrayTopic("ModulePositions", SwerveModulePosition.struct).publish();
        driveTimestampPublisher = driveStateTable.getDoubleTopic("Timestamp").publish();
        driveOdometryFrequencyPublisher = driveStateTable.getDoubleTopic("OdometryFrequency").publish();

        // Initialize field pose table
        poseTable = ntInstance.getTable("Pose");
        fieldPosePublisher = poseTable.getDoubleArrayTopic("robotPose").publish();
        fieldTypePublisher = poseTable.getStringTopic(".type").publish();

        // Initialize mechanism visualizations
        initializeMechanisms();
    }

    /**
     * Gets the singleton instance of DashboardManager.
     */
    public static synchronized DashboardManager getInstance() {
        if (instance == null) {
            instance = new DashboardManager();
        }
        return instance;
    }

    private void initializeMechanisms() {
        for (int i = 0; i < 4; i++) {
            moduleMechanisms[i] = new Mechanism2d(1, 1);

            moduleSpeeds[i] = moduleMechanisms[i]
                .getRoot("RootSpeed", 0.5, 0.5)
                .append(new MechanismLigament2d("Speed", 0.5, 0));

            moduleDirections[i] = moduleMechanisms[i]
                .getRoot("RootDirection", 0.5, 0.5)
                .append(new MechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.kWhite)));

            SmartDashboard.putData("Module " + i, moduleMechanisms[i]);
        }
    }

    /**
     * Configures the maximum speed used for module visualization scaling.
     */
    public void setMaxSpeed(double maxSpeed) {
        this.maxSpeed = maxSpeed;
    }

    // ============ Drive State Publishing ============

    /**
     * Publishes the complete drive state to NetworkTables.
     * This is the primary method for drivetrain telemetry.
     */
    public void publishDriveState(Pose2d pose, ChassisSpeeds speeds,
                                   SwerveModuleState[] moduleStates,
                                   SwerveModuleState[] moduleTargets,
                                   SwerveModulePosition[] modulePositions,
                                   double timestamp, double odometryPeriod) {
        // Publish structured data
        drivePosePublisher.set(pose);
        driveSpeedsPublisher.set(speeds);
        driveModuleStatesPublisher.set(moduleStates);
        driveModuleTargetsPublisher.set(moduleTargets);
        driveModulePositionsPublisher.set(modulePositions);
        driveTimestampPublisher.set(timestamp);
        driveOdometryFrequencyPublisher.set(1.0 / odometryPeriod);

        // Publish field pose
        publishFieldPose(pose);

        // Update mechanism visualizations
        updateModuleMechanisms(moduleStates);
    }

    private void publishFieldPose(Pose2d pose) {
        fieldTypePublisher.set("Field2d");
        poseArray[0] = pose.getX();
        poseArray[1] = pose.getY();
        poseArray[2] = pose.getRotation().getDegrees();
        fieldPosePublisher.set(poseArray);
    }

    private void updateModuleMechanisms(SwerveModuleState[] moduleStates) {
        for (int i = 0; i < 4 && i < moduleStates.length; i++) {
            moduleSpeeds[i].setAngle(moduleStates[i].angle);
            moduleDirections[i].setAngle(moduleStates[i].angle);
            moduleSpeeds[i].setLength(moduleStates[i].speedMetersPerSecond / (2 * maxSpeed));
        }
    }

    // ============ Custom Pose Publishing ============

    /**
     * Creates or retrieves a pose publisher for a custom topic.
     */
    public StructPublisher<Pose2d> getPosePublisher(String name) {
        return customPosePublishers.computeIfAbsent(name, key ->
            ntInstance.getStructTopic(key, Pose2d.struct).publish()
        );
    }

    /**
     * Publishes a pose to a custom topic.
     */
    public void publishPose(String name, Pose2d pose) {
        getPosePublisher(name).set(pose);
    }

    // ============ Double Value Publishing ============

    /**
     * Creates or retrieves a double publisher for a topic.
     */
    public DoublePublisher getDoublePublisher(String tableName, String key) {
        String fullKey = tableName + "/" + key;
        return doublePublishers.computeIfAbsent(fullKey, k -> {
            NetworkTable table = ntInstance.getTable(tableName);
            return table.getDoubleTopic(key).publish();
        });
    }

    /**
     * Publishes a double value to the specified table and key.
     */
    public void publishDouble(String tableName, String key, double value) {
        getDoublePublisher(tableName, key).set(value);
    }

    /**
     * Convenience method to publish to SmartDashboard table.
     */
    public void publishToSmartDashboard(String key, double value) {
        publishDouble("SmartDashboard", key, value);
    }

    // ============ Registered Suppliers (for periodic updates) ============

    /**
     * Registers a double supplier for periodic publishing.
     * Call updateRegisteredValues() periodically to publish all registered values.
     */
    public void registerDouble(String key, DoubleSupplier supplier) {
        doubleSuppliers.put(key, supplier);
        // Ensure publisher exists
        getDoublePublisher("SmartDashboard", key);
    }

    /**
     * Registers a pose supplier for periodic publishing.
     */
    public void registerPose(String name, Supplier<Pose2d> supplier) {
        poseSuppliers.put(name, supplier);
        // Ensure publisher exists
        getPosePublisher(name);
    }

    /**
     * Updates all registered values from their suppliers.
     * Call this from robotPeriodic() or a dedicated telemetry loop.
     */
    public void updateRegisteredValues() {
        // Update registered doubles
        for (Map.Entry<String, DoubleSupplier> entry : doubleSuppliers.entrySet()) {
            publishToSmartDashboard(entry.getKey(), entry.getValue().getAsDouble());
        }

        // Update registered poses
        for (Map.Entry<String, Supplier<Pose2d>> entry : poseSuppliers.entrySet()) {
            publishPose(entry.getKey(), entry.getValue().get());
        }
    }

    /**
     * Removes a registered double supplier.
     */
    public void unregisterDouble(String key) {
        doubleSuppliers.remove(key);
    }

    /**
     * Removes a registered pose supplier.
     */
    public void unregisterPose(String name) {
        poseSuppliers.remove(name);
    }

    // ============ Direct SmartDashboard Access (for compatibility) ============

    /**
     * Directly puts a number to SmartDashboard.
     * Prefer using registerDouble() for values that update periodically.
     */
    public void putNumber(String key, double value) {
        SmartDashboard.putNumber(key, value);
    }

    /**
     * Directly puts a boolean to SmartDashboard.
     */
    public void putBoolean(String key, boolean value) {
        SmartDashboard.putBoolean(key, value);
    }

    /**
     * Directly puts a string to SmartDashboard.
     */
    public void putString(String key, String value) {
        SmartDashboard.putString(key, value);
    }
}
