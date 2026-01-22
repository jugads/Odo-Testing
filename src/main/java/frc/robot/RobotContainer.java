// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;
import static frc.robot.Constants.DrivetrainConstants.kTARGET;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.LimelightHelpers.PoseEstimate;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.util.Limelight;
import frc.robot.util.TidalLock;

public class RobotContainer {

  private static final double MAX_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  private static final double MAX_ANGULAR_RATE = RotationsPerSecond.of(0.75).in(RadiansPerSecond);
  private static final double DEADBAND_PERCENT = 0.1;

  private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
      .withDeadband(MAX_SPEED * DEADBAND_PERCENT)
      .withRotationalDeadband(MAX_ANGULAR_RATE * DEADBAND_PERCENT)
      .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
  private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

  private final Telemetry logger = new Telemetry(MAX_SPEED);
  private final CommandXboxController joystick = new CommandXboxController(0);
  private final DashboardManager dashboard = DashboardManager.getInstance();

  public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  public final TidalLock tidalLock = new TidalLock();
  public final Limelight tagLimelight = new Limelight("limelight-intake");

  public RobotContainer() {
    configureDefaultCommand();
    configureButtonBindings();
    configureSysIdBindings();
    configureDashboard();
    drivetrain.registerTelemetry(logger::telemeterize);
  }

  private void configureDefaultCommand() {
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(() -> drive
            .withVelocityX(-joystick.getLeftY() * MAX_SPEED)
            .withVelocityY(-joystick.getLeftX() * MAX_SPEED)
            .withRotationalRate(-joystick.getRightX() * MAX_ANGULAR_RATE)));

    RobotModeTriggers.disabled()
        .whileTrue(drivetrain.applyRequest(() -> idle).ignoringDisable(true));
  }

  private void configureButtonBindings() {
    joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));

    joystick.b().whileTrue(drivetrain.applyRequest(() -> point
        .withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))));

    joystick.rightTrigger().whileTrue(drivetrain.DriveToPoint(kTARGET));

    joystick.leftTrigger().whileTrue(drivetrain.applyRequest(() -> drive
        .withVelocityX(-joystick.getLeftY() * MAX_SPEED)
        .withVelocityY(-joystick.getLeftX() * MAX_SPEED)
        .withRotationalRate(getTidalLockRotation())));

    joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
  }

  private void configureSysIdBindings() {
    joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
    joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
    joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
    joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));
  }

  private void configureDashboard() {
    dashboard.setMaxSpeed(MAX_SPEED);
    dashboard.registerPose("MyPose", drivetrain::getGlobalPose);
    dashboard.registerDouble("Bearing to Hub (deg)", drivetrain::getBearingToHubDegrees);
    dashboard.registerDouble("Heading Error to Hub (deg)", drivetrain::getHeadingErrorToHubDegrees);
  }

  private double getTidalLockRotation() {
    // headingErrorToHubDegrees: 0 = pointing at target
    return tidalLock.getOutput(
        drivetrain.getHeadingErrorToHubDegrees(),
        drivetrain.getState().Speeds.vyMetersPerSecond);
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
        drivetrain.applyRequest(() -> drive
            .withVelocityX(0.5)
            .withVelocityY(0)
            .withRotationalRate(0))
            .withTimeout(5.0),
        drivetrain.applyRequest(() -> idle));
  }

  public void dashboardUpdates() {
    // Upload gyro orientation to Limelight for MegaTag2 pose estimation
    tagLimelight.uploadGyro(drivetrain.getPigeon2().getRotation2d().getDegrees());

    // Publish debug info comparing Limelight vs Gyro odometry
    tagLimelight.publishDebugInfo(drivetrain.getGlobalPose());

    dashboard.updateRegisteredValues();
    updateVisionMeasurements();
  }

  private void updateVisionMeasurements() {
    PoseEstimate estimate = tagLimelight.getLimelightPoseEstimateData();
    if (estimate != null && estimate.tagCount > 0) {
      drivetrain.updateGlobalPoseWithVisionMeasurements(
          estimate.pose,
          estimate.timestampSeconds);
    }
  }

  public void onEnable() {
    tagLimelight.setThrottle(1);
    // Reset gyro and immediately upload to Limelight for MegaTag2 synchronization
    drivetrain.getPigeon2().setYaw(0);
    tagLimelight.uploadGyro(0);
  }

  public void onDisable() {
    tagLimelight.setThrottle(200);
  }
}
