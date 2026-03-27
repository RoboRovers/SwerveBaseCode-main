// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.Subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Util.RobotMap;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Climber extends SubsystemBase {
  /** Creates a new ExampleSubsystem. */
  public SparkMax climbMotor;
  public RelativeEncoder climberEncoder;

  public static final double climberSpeed = 0.75;
  public static final boolean climberInverted = false;
  public static final int climberCurrentLimit = 40;
  public static final double climberFactor = 1.0;


  public Climber() {  
    
    SparkMaxConfig climberConfig = new SparkMaxConfig();
    climberConfig.idleMode(IdleMode.kBrake);
    climberConfig.inverted(climberInverted);
    climberConfig.smartCurrentLimit(climberCurrentLimit);
    climberConfig.encoder.positionConversionFactor(climberFactor);

    climbMotor = new SparkMax(RobotMap.Map_DriveTrain.climbID, MotorType.kBrushless);
    climbMotor.configure(climberConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    climberEncoder = climbMotor.getEncoder();
  }

  public Command climbStop() {
    return runOnce(
        () -> {
         climbMotor.set(0);
        });
  }

  public Command climbUp() {
    return startEnd(
        () -> {
         climbMotor.set(climberSpeed);
        },
        () -> {
          climbMotor.set(0);
        });
  }

  public Command climbDown() {
    return startEnd(
        () -> {
         climbMotor.set(-climberSpeed);
        },
        () -> {
          climbMotor.set(0);
        });
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Climber Position", climberEncoder.getPosition());
  }
}
