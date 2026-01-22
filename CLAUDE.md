# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build & Test Commands

```bash
# Build the project
./gradlew build

# Run all tests
./gradlew test

# Deploy to RoboRIO
./gradlew deploy

# Run simulation with GUI
./gradlew simulateJava

# Clean build artifacts
./gradlew clean
```

Single test execution is done via standard Gradle test filtering:
```bash
./gradlew test --tests "frc.robot.util.LimelightTest"
./gradlew test --tests "frc.robot.util.LimelightTest.getTXReturnsSetValue"
```

## Architecture Overview

This is a WPILib 2026 FRC robot project using command-based architecture with CTRE Phoenix 6 swerve drive.

### Core Data Flow

```
Robot.java (TimedRobot lifecycle)
    │
    ├─→ robotPeriodic() → CommandScheduler.run() + dashboardUpdates()
    │
    └─→ autonomousInit()/teleopInit() → onEnable() → gyro reset + Limelight sync
                                                        ↓
RobotContainer
    │
    ├─→ CommandSwerveDrivetrain (primary subsystem)
    │       └─→ SwerveDrivePoseEstimator (odometry + vision fusion)
    │
    ├─→ Limelight → LimelightSubscriber (event-driven NetworkTable listeners)
    │       └─→ MegaTag2 pose estimation (botpose_orb_wpiblue)
    │
    └─→ DashboardManager (singleton for all NT publishing)
            └─→ Telemetry.telemeterize() + debug values
```

### Key Architectural Patterns

**Event-Driven NetworkTables**: `LimelightSubscriber` uses `NetworkTableListener` callbacks with `AtomicReference` storage instead of polling. Supports both `kValueRemote` (real robot) and `kValueLocal` (unit tests).

**Dual-Layer Pose Estimation**: Primary odometry via `SwerveDrivePoseEstimator` (gyro + wheel encoders), with MegaTag2 vision fusion when AprilTags are visible. Gyro must be uploaded to Limelight via `uploadGyro()` for MegaTag2 to work correctly.

**Centralized Publishing**: `DashboardManager.getInstance()` handles all NetworkTable publishing. Subsystems register suppliers via `registerDouble()`/`registerPose()`, called from `updateRegisteredValues()`.

### Important Files

- **Robot.java**: TimedRobot lifecycle, calls `onEnable()` in both `autonomousInit()` and `teleopInit()`
- **RobotContainer.java**: Command bindings, dashboard registration, vision measurement updates
- **CommandSwerveDrivetrain.java**: Swerve subsystem with pose estimator, autopilot support, SysId routines
- **LimelightSubscriber.java**: Event-driven MegaTag2 subscriber with debug publishing
- **DashboardManager.java**: Singleton for NT4 publishing, module visualization
- **TidalLock.java**: PID rotational lock; `getOutput(headingErrorDegrees, lateralVelocity)` returns rad/s
- **Constants.java**: Vision, TidalLock, and Drivetrain constants including hub positions

### Gyro-Vision Synchronization

Critical for MegaTag2 accuracy:
1. `onEnable()` resets Pigeon2 yaw to 0 and immediately uploads to Limelight
2. `dashboardUpdates()` uploads gyro every cycle via `tagLimelight.uploadGyro()`
3. Both `autonomousInit()` and `teleopInit()` call `onEnable()` to ensure sync

### Unit Conventions

All rotation uses **degrees** internally. `Math.toRadians()` is applied only at the `withRotationalRate()` boundary. Heading error convention: 0° = pointing at target, positive = target left (CCW). See [docs/UNIT-CONVENTIONS.md](docs/UNIT-CONVENTIONS.md) for full details.

### Testing Notes

Tests use `HAL.initialize()` and `NetworkTableInstance.getDefault().startLocal()` for WPILib simulation. Event-driven tests require `flush()` + brief wait for async listener processing:

```java
private void setValueAndWait(String key, double value) throws InterruptedException {
    ntInstance.getTable(tableName).getEntry(key).setDouble(value);
    ntInstance.flush();
    Thread.sleep(50);
}
```

## Dependencies

- WPILib 2026.2.1
- CTRE Phoenix 6 (swerve drive, SignalLogger)
- TheRekrab Autopilot (path following)
- JUnit 5.10.1 + Mockito 5.11.0
