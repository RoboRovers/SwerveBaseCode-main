// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.commands.Autos;
import frc.robot.commands.Drive;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Subsystems.Climber;
import frc.robot.Subsystems.Drive.Swerve;
import frc.robot.Util.Controller;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  
  // Replace with CommandPS4Controller or CommandJoystick if needed
  public Controller u_Controller;
  public Swerve s_Swerve;
  public Drive c_Drive;
  public Climber s_Climber;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureFiles();
    configureBindings();
    s_Swerve.setDefaultCommand(c_Drive);
    
  }

 
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    u_Controller.rightStick.button(2).toggleOnTrue(Commands.runOnce(() -> s_Swerve.zeroHeading()));
    u_Controller.rightStick.button(3).toggleOnTrue(s_Swerve.fieldOrientedToggle());
    u_Controller.rightStick.button(4).onTrue(s_Swerve.resetWheels()); //window looking button

    u_Controller.climbUp.whileTrue(s_Climber.climbUp());
    u_Controller.climbDown.whileTrue(s_Climber.climbDown());
    u_Controller.climbStop.whileTrue(s_Climber.climbStop());

  }

  public void configureFiles()
  {
    u_Controller = new Controller();
    s_Swerve = new Swerve();
    c_Drive = new Drive(s_Swerve, u_Controller.leftStick, u_Controller.rightStick);
    s_Climber = new Climber();

  }
  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    //Autonomous Command
    return Commands.none();
  }
}

