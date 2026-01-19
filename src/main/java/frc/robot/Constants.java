package frc.robot;
import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Degrees;

import com.therekrab.autopilot.APConstraints;
import com.therekrab.autopilot.APProfile;
import com.therekrab.autopilot.APTarget;
import com.therekrab.autopilot.Autopilot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class Constants {
    private Constants() {} // Prevent instantiation

    public static final class VisionConstants {
        public static final String kAPRILTAG_LL_NAME = "limelight-intake";
        public static final Translation2d kBLUEHUBPOSE = new Translation2d(4.634, 4.029);
        public static final Translation2d kREDHUBPOSE = new Translation2d(11.919, 4.029);
    }

    public static final class TidalLockConstants {
        public static final double kP = 0.15;
        public static final double kI = 0.1;
        public static final double kD = 0.0;
        public static final double kVELOCITY_MULTIPLIER = 0.1;
    }
    public static final class DrivetrainConstants {
        private static final APConstraints kConstraints = new APConstraints()
            .withAcceleration(10.0)
            .withJerk(2.0);
        private static final APProfile kProfile = new APProfile(kConstraints)
            .withErrorXY(Centimeters.of(2))
            .withErrorTheta(Degrees.of(0.5))
            .withBeelineRadius(Centimeters.of(8));

        public static final Autopilot kAutopilot = new Autopilot(kProfile);
        private static final Pose2d kTARGETPOSE = new Pose2d(2.608, 4.029, Rotation2d.fromDegrees(0.0));
        public static final APTarget kTARGET = new APTarget(kTARGETPOSE);
    }
}