package frc.robot.util;

import edu.wpi.first.math.controller.PIDController;
import frc.robot.DashboardManager;

import static frc.robot.Constants.TidalLockConstants.*;

/**
 * PID-based rotational lock toward a target.
 * All angles are in degrees. 0 degrees error = pointing at target.
 * Output is in rad/s for use with SwerveRequest.withRotationalRate().
 */
public class TidalLock {
    private final PIDController pid = new PIDController(kP, kI, kD);
    private final DashboardManager dashboard = DashboardManager.getInstance();

    public TidalLock() {
        // Enable continuous input so PID handles the -180/180 wraparound
        pid.enableContinuousInput(-180, 180);
    }

    /**
     * Calculates the rotational rate to point the robot at the target.
     *
     * @param headingErrorDegrees Error between robot heading and target bearing in degrees.
     *                            0 = pointing at target. Positive = target is to the left (CCW).
     * @param lateralVelocity Robot lateral velocity in m/s (for feedforward compensation)
     * @return Rotational rate in rad/s for use with withRotationalRate()
     */
    public double getOutput(double headingErrorDegrees, double lateralVelocity) {
        double velocityCompensationDegPerSec = lateralVelocity * kVELOCITY_MULTIPLIER;
        dashboard.publishToSmartDashboard("TidalLock/Error (deg)", headingErrorDegrees);
        dashboard.publishToSmartDashboard("TidalLock/Velocity Comp (deg/s)", velocityCompensationDegPerSec);
        // PID setpoint is 0 (on target), measurement is the error
        double pidOutputDegPerSec = pid.calculate(headingErrorDegrees, 0);
        double totalDegPerSec = pidOutputDegPerSec + velocityCompensationDegPerSec;
        dashboard.publishToSmartDashboard("TidalLock/Output (deg/s)", totalDegPerSec);
        // Convert degrees/sec to rad/sec for SwerveRequest
        return Math.toRadians(totalDegPerSec);
    }
}
