package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * Telemetry class that handles swerve drive state logging.
 * Delegates NetworkTables publishing to DashboardManager and handles
 * CTRE SignalLogger separately for data logging.
 */
public class Telemetry {
    private final DashboardManager dashboard;

    /**
     * Construct a telemetry object, with the specified max speed of the robot
     *
     * @param maxSpeed Maximum speed in meters per second
     */
    public Telemetry(double maxSpeed) {
        dashboard = DashboardManager.getInstance();
        dashboard.setMaxSpeed(maxSpeed);
        SignalLogger.start();
    }

    /** Accept the swerve drive state and telemeterize it to NetworkTables and SignalLogger. */
    public void telemeterize(SwerveDriveState state) {
        // Publish to NetworkTables via DashboardManager
        dashboard.publishDriveState(
            state.Pose,
            state.Speeds,
            state.ModuleStates,
            state.ModuleTargets,
            state.ModulePositions,
            state.Timestamp,
            state.OdometryPeriod
        );

        // Also write to CTRE log file
        logToSignalLogger(state);
    }

    private void logToSignalLogger(SwerveDriveState state) {
        SignalLogger.writeStruct("DriveState/Pose", Pose2d.struct, state.Pose);
        SignalLogger.writeStruct("DriveState/Speeds", ChassisSpeeds.struct, state.Speeds);
        SignalLogger.writeStructArray("DriveState/ModuleStates", SwerveModuleState.struct, state.ModuleStates);
        SignalLogger.writeStructArray("DriveState/ModuleTargets", SwerveModuleState.struct, state.ModuleTargets);
        SignalLogger.writeStructArray("DriveState/ModulePositions", SwerveModulePosition.struct, state.ModulePositions);
        SignalLogger.writeDouble("DriveState/OdometryPeriod", state.OdometryPeriod, "seconds");
    }
}
