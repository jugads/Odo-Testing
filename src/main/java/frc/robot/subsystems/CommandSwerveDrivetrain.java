package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;
import static frc.robot.Constants.DrivetrainConstants.*;
import static frc.robot.Constants.VisionConstants.*;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.therekrab.autopilot.APTarget;
import com.therekrab.autopilot.Autopilot.APResult;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Class that extends the Phoenix 6 SwerveDrivetrain class and implements
 * Subsystem so it can easily be used in command-based projects.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {

  private static final double SIM_LOOP_PERIOD = 0.004; // 4 ms
  private static final Rotation2d BLUE_ALLIANCE_PERSPECTIVE = Rotation2d.kZero;
  private static final Rotation2d RED_ALLIANCE_PERSPECTIVE = Rotation2d.k180deg;

  // Autopilot heading PID gains (operates in degrees, output in deg/s)
  // Scaled from prior radians-based gains: 4.0 * (PI/180) ≈ 0.07
  private static final double HEADING_P = 0.07;
  private static final double HEADING_I = 0.000175;
  private static final double HEADING_D = 0.0;

  private Notifier simNotifier = null;
  private double lastSimTime;
  private boolean hasAppliedOperatorPerspective = false;

  private final PIDController headingController = createHeadingController();

  private static PIDController createHeadingController() {
    PIDController controller = new PIDController(HEADING_P, HEADING_I, HEADING_D);
    controller.enableContinuousInput(-180, 180);
    return controller;
  }

  private final SwerveRequest.SysIdSwerveTranslation translationCharacterization =
      new SwerveRequest.SysIdSwerveTranslation();
  private final SwerveRequest.SysIdSwerveSteerGains steerCharacterization =
      new SwerveRequest.SysIdSwerveSteerGains();
  private final SwerveRequest.SysIdSwerveRotation rotationCharacterization =
      new SwerveRequest.SysIdSwerveRotation();

  private final SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(
      getKinematics(),
      getPigeon2().getRotation2d(),
      getModulePositions(),
      new Pose2d());

  private final SysIdRoutine sysIdRoutineTranslation = new SysIdRoutine(
      new SysIdRoutine.Config(
          null,
          Volts.of(4),
          null,
          state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())),
      new SysIdRoutine.Mechanism(
          output -> setControl(translationCharacterization.withVolts(output)),
          null,
          this));

  private final SysIdRoutine sysIdRoutineSteer = new SysIdRoutine(
      new SysIdRoutine.Config(
          null,
          Volts.of(7),
          null,
          state -> SignalLogger.writeString("SysIdSteer_State", state.toString())),
      new SysIdRoutine.Mechanism(
          volts -> setControl(steerCharacterization.withVolts(volts)),
          null,
          this));

  private final SysIdRoutine sysIdRoutineRotation = new SysIdRoutine(
      new SysIdRoutine.Config(
          Volts.of(Math.PI / 6).per(Second),
          Volts.of(Math.PI),
          null,
          state -> SignalLogger.writeString("SysIdRotation_State", state.toString())),
      new SysIdRoutine.Mechanism(
          output -> {
            setControl(rotationCharacterization.withRotationalRate(output.in(Volts)));
            SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
          },
          null,
          this));

  private SysIdRoutine sysIdRoutineToApply = sysIdRoutineTranslation;

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, modules);
    initializeSimulationIfNeeded();
  }

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants,
      double odometryUpdateFrequency,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, odometryUpdateFrequency, modules);
    initializeSimulationIfNeeded();
  }

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants,
      double odometryUpdateFrequency,
      Matrix<N3, N1> odometryStandardDeviation,
      Matrix<N3, N1> visionStandardDeviation,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, odometryUpdateFrequency, odometryStandardDeviation,
        visionStandardDeviation, modules);
    initializeSimulationIfNeeded();
  }

  private void initializeSimulationIfNeeded() {
    if (Utils.isSimulation()) {
      startSimThread();
    }
  }

  public Command applyRequest(Supplier<SwerveRequest> request) {
    return run(() -> this.setControl(request.get()));
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysIdRoutineToApply.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysIdRoutineToApply.dynamic(direction);
  }

  @Override
  public void periodic() {
    updateOperatorPerspective();
    poseEstimator.update(getPigeon2().getRotation2d(), getModulePositions());
  }

  private void updateOperatorPerspective() {
    if (!hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
      DriverStation.getAlliance().ifPresent(alliance -> {
        Rotation2d perspective = (alliance == Alliance.Red)
            ? RED_ALLIANCE_PERSPECTIVE
            : BLUE_ALLIANCE_PERSPECTIVE;
        setOperatorPerspectiveForward(perspective);
        hasAppliedOperatorPerspective = true;
      });
    }
  }

  private void startSimThread() {
    lastSimTime = Utils.getCurrentTimeSeconds();
    simNotifier = new Notifier(() -> {
      final double currentTime = Utils.getCurrentTimeSeconds();
      double deltaTime = currentTime - lastSimTime;
      lastSimTime = currentTime;
      updateSimState(deltaTime, RobotController.getBatteryVoltage());
    });
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }

  @Override
  public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
    super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds));
  }

  @Override
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    super.addVisionMeasurement(
        visionRobotPoseMeters,
        Utils.fpgaToCurrentTime(timestampSeconds),
        visionMeasurementStdDevs);
  }

  @Override
  public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    return super.samplePoseAt(Utils.fpgaToCurrentTime(timestampSeconds));
  }

  public double getDistanceFromHub() {
    Translation2d hubPose = getAllianceHubPose();
    return poseEstimator.getEstimatedPosition().getTranslation().getDistance(hubPose);
  }

  private Translation2d getAllianceHubPose() {
    return DriverStation.getAlliance()
        .map(alliance -> alliance == Alliance.Blue ? kBLUEHUBPOSE : kREDHUBPOSE)
        .orElse(kBLUEHUBPOSE);
  }

  /**
   * Gets the absolute field bearing from the robot to the hub in degrees.
   * 0 degrees = positive X axis (toward red alliance wall).
   */
  public double getBearingToHubDegrees() {
    Translation2d robot = poseEstimator.getEstimatedPosition().getTranslation();
    Translation2d hub = kBLUEHUBPOSE;
    double dx = hub.getX() - robot.getX();
    double dy = hub.getY() - robot.getY();
    return Math.toDegrees(Math.atan2(dy, dx));
  }

  /**
   * Gets the heading error to the hub in degrees.
   * 0 degrees = robot is pointing directly at the hub (target).
   * Positive = hub is to the left (CCW), Negative = hub is to the right (CW).
   */
  public double getHeadingErrorToHubDegrees() {
    double bearing = getBearingToHubDegrees();
    double robotHeading = getPigeon2().getYaw().getValueAsDouble();
    double error = bearing - robotHeading;
    // Normalize to -180 to 180
    while (error > 180) error -= 360;
    while (error < -180) error += 360;
    return error;
  }

  public SwerveModulePosition[] getModulePositions() {
    return getState().ModulePositions;
  }

  public Pose2d getGlobalPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void updateGlobalPoseWithVisionMeasurements(Pose2d visionMeasurements, double timestamp) {
    poseEstimator.addVisionMeasurement(visionMeasurements, timestamp);
  }

  public Command DriveToPoint(APTarget target) {
    return this.run(() -> executeAutopilot(target))
        .until(() -> kAutopilot.atTarget(this.getGlobalPose(), target))
        .andThen(() -> this.setControl(new SwerveRequest.Idle()));
  }

  private void executeAutopilot(APTarget target) {
    APResult output = kAutopilot.calculate(getGlobalPose(), getState().Speeds, target);

    double veloX = output.vx().in(MetersPerSecond);
    double veloY = output.vy().in(MetersPerSecond);
    // PID operates in degrees, output converted to rad/s for withRotationalRate()
    double rotationalRateDegPerSec = headingController.calculate(
        getGlobalPose().getRotation().getDegrees(),
        output.targetAngle().getDegrees());
    double rotationalRateRadPerSec = Math.toRadians(rotationalRateDegPerSec);

    setControl(new SwerveRequest.FieldCentric()
        .withVelocityX(veloX)
        .withVelocityY(veloY)
        .withRotationalRate(rotationalRateRadPerSec));
  }
}
