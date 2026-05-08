// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.commands.Autos;
import frc.robot.commands.Drive;
import frc.robot.commands.Shoot;
import frc.robot.commands.ShootFaster;
import frc.robot.commands.ShootSlower;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Drive.Swerve;
import frc.robot.Util.Controller;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */

public class RobotContainer {  
  public Controller u_Controller;
  public Swerve s_Swerve;
  public Drive c_Drive;
  public Shooter s_Shooter;
  public SendableChooser<Command> autochooser;
  public Autos autos;

  /** The container for the robot. Contains subsystems, OI devices, and commands. **/
  public RobotContainer() {
      configureFiles();
      configureBindings();
      s_Swerve.setDefaultCommand(c_Drive);  
      autochooser = AutoBuilder.buildAutoChooser();
      autochooser = new SendableChooser<Command>(); 
      autochooser.addOption("LMid", new PathPlannerAuto("LMid"));
      autochooser.addOption("RMid", new PathPlannerAuto("RMid"));
      autochooser.addOption("LSweep", new PathPlannerAuto("LSweep"));
      autochooser.addOption("RSweep", new PathPlannerAuto("RSweep"));
      autochooser.addOption("LClear", new PathPlannerAuto("LClear"));
      autochooser.addOption("RClear", new PathPlannerAuto("RClear"));
      autochooser.addOption("LOut", new PathPlannerAuto("LOut"));
      
      SmartDashboard.putData("Auto Choooser", autochooser);
  }
 
  private void configureBindings() {
      u_Controller.leftStick.button(2).toggleOnTrue(Commands.runOnce(() -> s_Swerve.zeroHeading()));
      u_Controller.leftStick.button(3).toggleOnTrue(s_Swerve.fieldOrientedToggle());
      u_Controller.leftStick.button(4).onTrue(s_Swerve.resetWheels()); //window looking button

      u_Controller.shootStop.onTrue(Commands.runOnce(() -> s_Shooter.stop()));
      u_Controller.shootStart.onTrue(new Shoot(s_Shooter));
      u_Controller.shootInc.onTrue(new ShootFaster(s_Shooter));
      u_Controller.shootDec.onTrue(new ShootSlower(s_Shooter));
  }

  public void configureFiles()
  {
      u_Controller = new Controller();
      s_Swerve = new Swerve();
      c_Drive = new Drive(s_Swerve, u_Controller.leftStick, u_Controller.rightStick);
      s_Shooter = new Shooter(); 
      autos = new Autos(c_Drive, s_Swerve);}

  /** Use this to pass the autonomous command to the main {@link Robot} class.
   * @return the command to run in autonomous **/

  public Command getAutonomousCommand() {
      //Autonomous Command
      return autochooser.getSelected();
  }
}

