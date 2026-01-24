// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class Autos {
  /** Creates a new Autos. */
  CommandSwerveDrivetrain drivetrain;
  public Autos(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;
    // Use addRequirements() here to declare subsystem dependencies.
  }

  public Command testAuto() {
    System.out.println("Running test auto");
    try{
        // Load the path you want to follow using its name in the GUI
        PathPlannerPath path = PathPlannerPath.fromPathFile("TestPath");
        // Create a path following command using AutoBuilder. This will also trigger event markers.
        drivetrain.resetGlobalPose(new Pose2d(3.574, 6.343, Rotation2d.fromDegrees(-90)));
        drivetrain.getPigeon2().setYaw(-90);
        return AutoBuilder.followPath(path);
    } catch (Exception e) {
        System.out.println("Big oops: " + e.getMessage().toString() + e.getStackTrace().toString());
        return Commands.none();
    }
  }

 
}
