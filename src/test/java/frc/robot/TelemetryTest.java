package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;

public class TelemetryTest {

    private Telemetry telemetry;
    private static final double MAX_SPEED = 4.5;

    @BeforeEach
    void setUp() {
        HAL.initialize(500, 0);
        NetworkTableInstance.getDefault().startLocal();
        telemetry = new Telemetry(MAX_SPEED);
    }

    @Test
    void constructorCreatesInstance() {
        assertNotNull(telemetry);
    }

    @Test
    void constructorWithDifferentMaxSpeed() {
        Telemetry customTelemetry = new Telemetry(6.0);
        assertNotNull(customTelemetry);
    }

    @Test
    void telemeterizeDoesNotThrowWithValidState() {
        SwerveDriveState state = createMockSwerveDriveState();
        assertDoesNotThrow(() -> telemetry.telemeterize(state));
    }

    @Test
    void telemeterizePublishesPoseToNetworkTables() {
        SwerveDriveState state = createMockSwerveDriveState();
        telemetry.telemeterize(state);

        double[] poseArray = NetworkTableInstance.getDefault()
            .getTable("Pose")
            .getEntry("robotPose")
            .getDoubleArray(new double[0]);

        assertEquals(3, poseArray.length);
    }

    @Test
    void telemeterizePublishesDriveState() {
        SwerveDriveState state = createMockSwerveDriveState();
        telemetry.telemeterize(state);

        assertTrue(
            NetworkTableInstance.getDefault()
                .getTable("DriveState")
                .containsKey("Timestamp")
        );
    }

    private SwerveDriveState createMockSwerveDriveState() {
        SwerveDriveState state = new SwerveDriveState();
        state.Pose = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(45));
        state.Speeds = new ChassisSpeeds(1.0, 0.5, 0.1);
        state.ModuleStates = new SwerveModuleState[] {
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0))
        };
        state.ModuleTargets = new SwerveModuleState[] {
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(1.0, Rotation2d.fromDegrees(0))
        };
        state.ModulePositions = new SwerveModulePosition[] {
            new SwerveModulePosition(0.0, Rotation2d.fromDegrees(0)),
            new SwerveModulePosition(0.0, Rotation2d.fromDegrees(0)),
            new SwerveModulePosition(0.0, Rotation2d.fromDegrees(0)),
            new SwerveModulePosition(0.0, Rotation2d.fromDegrees(0))
        };
        state.Timestamp = 0.0;
        state.OdometryPeriod = 0.02;
        return state;
    }
}
