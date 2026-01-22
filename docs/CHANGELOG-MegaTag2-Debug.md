# MegaTag2 Debug and Event-Driven Architecture Changes

## Overview
This changelog documents the changes made to address incorrect and inconsistent Pose2d and angle-to-hub values observed during real-life testing.

## Changes Made

### 1. Switched from MegaTag1 to MegaTag2
- **File:** [LimelightSubscriber.java:77](../src/main/java/frc/robot/util/LimelightSubscriber.java#L77)
- Changed NetworkTable subscription from `botpose_wpiblue` (MegaTag1) to `botpose_orb_wpiblue` (MegaTag2)
- MegaTag2 uses gyro fusion for better accuracy and requires robot orientation to be uploaded via `uploadGyro()` or `uploadRobotOrientation()`
- Set `isMegaTag2 = true` in PoseEstimate to correctly identify the algorithm being used

### 2. Added Debug Dashboard Values
New debug information is now published to SmartDashboard when `publishDebugInfo()` is called periodically from `RobotContainer.dashboardUpdates()`.

#### Limelight Raw Data Breakdown:
| Key | Description |
|-----|-------------|
| `LL/Raw X (m)` | Raw X position from MegaTag2 |
| `LL/Raw Y (m)` | Raw Y position from MegaTag2 |
| `LL/Raw Z (m)` | Raw Z position from MegaTag2 |
| `LL/Raw Roll (deg)` | Raw roll angle |
| `LL/Raw Pitch (deg)` | Raw pitch angle |
| `LL/Raw Yaw (deg)` | Raw yaw angle |
| `LL/Latency (ms)` | Pipeline latency |
| `LL/Tag Count` | Number of AprilTags detected |
| `LL/Tag Span (m)` | Distance span between detected tags |
| `LL/Avg Tag Dist (m)` | Average distance to detected tags |
| `LL/Avg Tag Area` | Average area of detected tags |

#### Limelight Targeting Data:
| Key | Description |
|-----|-------------|
| `LL/TX (deg)` | Horizontal offset to target |
| `LL/TY (deg)` | Vertical offset to target |
| `LL/Has Target` | 1.0 if target detected, 0.0 otherwise |
| `LL/Uploaded Gyro Yaw (deg)` | Last gyro yaw sent to Limelight |
| `LL/Valid Estimate` | 1.0 if pose estimate is valid |
| `LL/Is MegaTag2` | 1.0 if using MegaTag2 algorithm |

#### Gyro/Odometry Pose:
| Key | Description |
|-----|-------------|
| `Gyro/X (m)` | X position from drivetrain odometry |
| `Gyro/Y (m)` | Y position from drivetrain odometry |
| `Gyro/Yaw (deg)` | Yaw angle from drivetrain odometry |

#### Limelight vs Gyro Comparison:
| Key | Description |
|-----|-------------|
| `Diff/X (m)` | Limelight X - Gyro X |
| `Diff/Y (m)` | Limelight Y - Gyro Y |
| `Diff/Yaw (deg)` | Limelight Yaw - Gyro Yaw (normalized to -180 to 180) |
| `Diff/Distance (m)` | Euclidean distance between poses |

### 3. Fixed Orientation Initialization
- **File:** [RobotContainer.java:135-136](../src/main/java/frc/robot/RobotContainer.java#L135-L136)
  - `onEnable()` now immediately uploads gyro value (0) to Limelight after resetting Pigeon2 yaw
  - This ensures MegaTag2 has synchronized orientation data from the start

- **File:** [Robot.java:48](../src/main/java/frc/robot/Robot.java#L48)
  - `autonomousInit()` now calls `onEnable()` to ensure gyro synchronization at autonomous start
  - Previously only `teleopInit()` called `onEnable()`, causing potential misalignment in auto

### 4. New API Methods
Added to `LimelightSubscriber` and exposed via `Limelight` wrapper:
- `getRawPoseData()` - Returns the raw double[] array from MegaTag2
- `getLastUploadedGyroYaw()` - Returns the last gyro yaw value sent to Limelight
- `publishDebugInfo(Pose2d gyroPose)` - Publishes all debug values to SmartDashboard

## Files Modified
- `src/main/java/frc/robot/util/LimelightSubscriber.java`
- `src/main/java/frc/robot/util/Limelight.java`
- `src/main/java/frc/robot/RobotContainer.java`
- `src/main/java/frc/robot/Robot.java`

## Testing
All 79 existing JUnit tests pass after these changes.

---

## TODO

### Comprehensive JUnit Testing Needed

The following classes require more comprehensive unit test coverage:

#### DashboardManager
- [ ] Test singleton pattern behavior
- [ ] Test `registerDouble()` and `registerPose()` supplier registration
- [ ] Test `updateRegisteredValues()` correctly invokes all registered suppliers
- [ ] Test `publishDriveState()` publishes all expected values to NetworkTables
- [ ] Test `publishToSmartDashboard()` correctly publishes to SmartDashboard table
- [ ] Test `getPosePublisher()` and `getDoublePublisher()` caching behavior
- [ ] Test module mechanism visualization updates

#### LimelightSubscriber
- [ ] Test MegaTag2 subscription (`botpose_orb_wpiblue`) receives data correctly
- [ ] Test `parsePoseEstimate()` correctly parses raw array data
- [ ] Test `parseRawFiducials()` handles various tag counts
- [ ] Test `uploadGyro()` and `uploadRobotOrientation()` update `lastUploadedGyroYaw`
- [ ] Test `publishDebugInfo()` publishes all expected dashboard values
- [ ] Test thread-safety of AtomicReference getters under concurrent access
- [ ] Test `close()` properly removes listeners and closes subscribers
- [ ] Test event listeners fire correctly for both `kValueRemote` and `kValueLocal` events
- [ ] Test `isMegaTag2` flag is correctly set to `true` in PoseEstimate
