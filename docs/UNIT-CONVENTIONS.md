# Unit Conventions: Rotation and Angular Measurements

All rotation and angular measurements in this codebase use **degrees** as the standard unit. Output to `SwerveRequest.withRotationalRate()` is always in **rad/s**, converted explicitly via `Math.toRadians()` at the boundary.

## Convention: 0 Degrees = Target

For TidalLock and heading error calculations, **0 degrees means the robot is pointing directly at the target**.

- Positive error = target is to the left (CCW rotation needed)
- Negative error = target is to the right (CW rotation needed)

## Ambiguous Unit Locations to Watch

| Location | Value | Unit | Notes |
|----------|-------|------|-------|
| `MAX_ANGULAR_RATE` (RobotContainer:27) | `RotationsPerSecond.of(0.75).in(RadiansPerSecond)` | rad/s | Clear via WPILib Units API |
| `withRotationalRate()` (SwerveRequest) | — | rad/s | WPILib API contract |
| `getPigeon2().getYaw().getValueAsDouble()` | — | degrees | CTRE Pigeon2 always returns degrees |
| `getPigeon2().getRotation2d().getDegrees()` | — | degrees | Explicit conversion |
| `kVELOCITY_MULTIPLIER` (Constants:27) | 0.1 | deg/s per m/s | Feedforward gain — produces deg/s from m/s lateral velocity |
| `HEADING_P` (CommandSwerveDrivetrain:46) | 0.07 | (deg/s) per deg | Autopilot heading PID proportional gain |
| `HEADING_I` (CommandSwerveDrivetrain:47) | 0.000175 | (deg/s) per (deg*s) | Autopilot heading PID integral gain |
| `kP` (TidalLockConstants) | 0.15 | (deg/s) per deg | TidalLock PID proportional gain |
| `kI` (TidalLockConstants) | 0.1 | (deg/s) per (deg*s) | TidalLock PID integral gain |

## Conversion Boundary

The **only** place where degrees are converted to radians is at the output of rotation controllers, immediately before calling `withRotationalRate()`:

- `TidalLock.getOutput()` → returns `Math.toRadians(totalDegPerSec)`
- `CommandSwerveDrivetrain.executeAutopilot()` → `Math.toRadians(rotationalRateDegPerSec)`