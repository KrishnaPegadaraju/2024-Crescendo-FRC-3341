package frc.robot.commands.auto;
// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.swerve.SwerveDrive;

public class AutoPath extends SequentialCommandGroup {

  SwerveDrive swerve;
  boolean firstPath;
  Pose2d initialPose;

  /**
   * Creates a new SwerveAuto.
   * 
   * @param pathName Name of path in RIO's data folder
   * @param swerve   SwerveDrive subsystem
   */
  public AutoPath(String pathName, SwerveDrive swerve, PIDConstants translational, PIDConstants rotational, boolean firstPath) {
    this.swerve = swerve;
    
    // Load path from PathPlannerLib
    PathPlannerPath path;
    try {
      path = PathPlannerPath.fromPathFile(pathName);
    } catch (Exception e) {
      DriverStation.reportError("Failed to load path: " + pathName, e.getStackTrace());
      return;
    }

    PathPlannerLogging.setLogActivePathCallback((poses) -> {
      this.swerve.getField().getObject("traj").setPoses(poses);
    });

    var swerveAuto = AutoBuilder.followPath(path);

    // Setting voltage to 0 is necessary in order to stop robot
    addCommands(swerveAuto.beforeStarting(() -> {
      if(firstPath == true){
        swerve.resetPose(path.getStartingHolonomicPose().orElse(new Pose2d()));
      }
    }).finallyDo(() -> {
      swerve.setModulesPositions(0, 0);
      swerve.setModuleVoltages(0, 0);
    }));
  }
  
}
