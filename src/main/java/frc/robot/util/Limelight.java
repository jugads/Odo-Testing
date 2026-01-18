package frc.robot.util;

import frc.robot.LimelightHelpers.PoseEstimate;

/**
 * High-level wrapper for Limelight camera access.
 * Delegates to LimelightSubscriber for event-driven data access.
 *
 * This class provides a simple API for accessing Limelight data
 * while the underlying LimelightSubscriber handles the event-driven
 * NetworkTable subscriptions for optimal performance.
 */
public class Limelight {

    private final LimelightSubscriber subscriber;
    private final String name;

    /**
     * Creates a new Limelight wrapper with event-driven subscriptions.
     *
     * @param limelightName The name of the Limelight (e.g., "limelight-intake")
     */
    public Limelight(String limelightName) {
        this.name = limelightName;
        this.subscriber = new LimelightSubscriber(limelightName);
    }

    /**
     * @return Horizontal offset from crosshair to target in degrees
     */
    public double getTX() {
        return subscriber.getTX();
    }

    /**
     * @return Vertical offset from crosshair to target in degrees
     */
    public double getTY() {
        return subscriber.getTY();
    }

    /**
     * @return True if the Limelight sees a valid target
     */
    public boolean isSeeingValidTarget() {
        return subscriber.hasValidTarget();
    }

    /**
     * Gets the latest pose estimate from the Limelight.
     * Uses event-driven subscription for optimal performance.
     *
     * @return The latest PoseEstimate, or an empty estimate if no data
     */
    public PoseEstimate getLimelightPoseEstimateData() {
        return subscriber.getPoseEstimate();
    }

    /**
     * @return True if the current pose estimate has valid tag data
     */
    public boolean hasValidPoseEstimate() {
        return subscriber.hasValidPoseEstimate();
    }

    /**
     * Uploads the robot's gyro orientation to the Limelight for MegaTag2.
     * This helps the Limelight constrain the localization problem.
     *
     * @param angle The robot's yaw angle in degrees
     */
    public void uploadGyro(double angle) {
        subscriber.uploadGyro(angle);
    }

    /**
     * Sets the Limelight throttle (update rate).
     *
     * @param throttle The throttle value (lower = faster updates)
     */
    public void setThrottle(double throttle) {
        subscriber.setThrottle(throttle);
    }

    /**
     * Gets the underlying subscriber for advanced access.
     */
    public LimelightSubscriber getSubscriber() {
        return subscriber;
    }

    /**
     * Gets the Limelight name.
     */
    public String getName() {
        return name;
    }

    /**
     * Closes the underlying subscriber.
     * Call this when the Limelight is no longer needed.
     */
    public void close() {
        subscriber.close();
    }
}
