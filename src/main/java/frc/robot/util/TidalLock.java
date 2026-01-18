package frc.robot.util;

import edu.wpi.first.math.controller.PIDController;
import frc.robot.DashboardManager;

import static frc.robot.Constants.TidalLockConstants.*;

public class TidalLock {
    private final PIDController pid = new PIDController(kP, kI, kD);
    private final DashboardManager dashboard = DashboardManager.getInstance();

    public TidalLock() {
    }

    public double getOutput(double robotAngle, double desiredAngle, double dy) {
        double velocityComponent = dy * kVELOCITY_MULTIPLIER;
        dashboard.publishToSmartDashboard("Tidallock dy multi", velocityComponent);
        return pid.calculate(robotAngle, desiredAngle) + velocityComponent;
    }
}
