// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.controllers.PathFollowingController;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Util.Constants.AutoConstants;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Drive.Swerve;

public final class Autos {
    private Drive s_Drive;
    private Swerve s_Swerve;
    private RobotConfig config;
    private PIDController transConstants = new PIDController(AutoConstants.kPTranslation, AutoConstants.kITranslation, AutoConstants.kDTranslation);
    private PIDController rotConstants = new PIDController(AutoConstants.kPTheta, AutoConstants.kITheta, AutoConstants.kDTheta);

    private Autos(Drive s_Drive, Swerve s_Swerve, Climber s_Climber) {
        this.s_Swerve = s_Swerve;
        this.s_Drive = s_Drive;

        try 
        {
            this.config = RobotConfig.fromGUISettings();
        }  
        catch (Exception e) 
        {
            e.printStackTrace();
        }

        AutoBuilder.configure(
            s_Swerve::getPose, 
            s_Swerve::resetOdometry, 
            s_Swerve::getRobotRelativeSpeeds,
            s_Swerve::setModuleStates,
            pathController,
            this.config,
            s_Swerve::allianceCheck,
            s_Swerve);

        NamedCommands.registerCommand("Face Forward Wheels", Commands.runOnce(s_Swerve::faceAllFoward));
        NamedCommands.registerCommand("Face Right Wheels", Commands.runOnce(s_Swerve::faceAllRight));
    }

    public PathFollowingController pathController = new PPHolonomicDriveController(
        new PIDConstants(transConstants.getP(), transConstants.getI(), transConstants.getD()),
        new PIDConstants(rotConstants.getP(), rotConstants.getI(), rotConstants.getD()) 
    );
}
