package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import frc.robot.Util.RobotMap;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Util.Constants.ShooterConstants;


public class Shooter extends SubsystemBase {
    private SparkFlex shootIndex;
    private SparkFlex shootRoller;
    private SparkMax shootIntake;

    private RelativeEncoder rollerEncoder;
    private RelativeEncoder indexEncoder;
    private RelativeEncoder intakeEncoder;

    public Shooter()
    {
        SparkFlexConfig shootRollerConfig = new SparkFlexConfig();
        shootRollerConfig.idleMode(IdleMode.kCoast);
        shootRollerConfig.inverted(ShooterConstants.shootRollerInverted);
        shootRollerConfig.smartCurrentLimit(ShooterConstants.shootRollerCurrentLimit);
        shootRollerConfig.closedLoop.p(0.9);    
        shootRollerConfig.closedLoop.i(0.0000000001);
        shootRollerConfig.closedLoop.d(0.0000000001);
        shootRollerConfig.closedLoop.outputRange(-1,1);
        shootRoller = new SparkFlex(RobotMap.Map_DriveTrain.shootRollerID, MotorType.kBrushless);
        shootRoller.configure(shootRollerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rollerEncoder = shootRoller.getEncoder();
        
        SparkFlexConfig shootIndexConfig = new SparkFlexConfig();
        shootIndexConfig.idleMode(IdleMode.kCoast);
        shootIndexConfig.inverted(ShooterConstants.shootIndexInverted);
        shootIndexConfig.smartCurrentLimit(ShooterConstants.shootIndexCurrentLimit);
        shootIndex = new SparkFlex(RobotMap.Map_DriveTrain.shootIndexID, MotorType.kBrushless);
        shootIndex.configure(shootIndexConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        indexEncoder = shootIndex.getEncoder();

        SparkMaxConfig shootIntakeConfig = new SparkMaxConfig();
        shootIntakeConfig.idleMode(IdleMode.kCoast);
        shootIntakeConfig.inverted(ShooterConstants.shootIntakeInverted);
        shootIntakeConfig.smartCurrentLimit(ShooterConstants.shootIntakeCurrentLimit);
        shootIntake = new SparkMax(RobotMap.Map_DriveTrain.shootIntakeID, MotorType.kBrushless);
        shootIntake.configure(shootIntakeConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        intakeEncoder = shootIntake.getEncoder();
    } 

    public void shoot()
    {
        //shootIndex.set(ShooterConstants.shootIndexSpeed);
        //shootIntake.set(ShooterConstants.shootIntakeSpeed);   
        shootRoller.set(ShooterConstants.shootRollerSpeed);
    }

    public void stop()
    {
        shootIndex.set(0);
        shootRoller.set(0);
        shootIntake.set(0);
    }

    public double getSpeed()
    {
        return shootRoller.get();
    }

    public void setSpeed(double speed)
    {
        shootRoller.set(speed);
    }

    @Override
    public void periodic()
    {
        SmartDashboard.putNumber("Shooter Roller Velocity", rollerEncoder.getVelocity());
        SmartDashboard.putNumber("Shooter Index Velocity", indexEncoder.getVelocity());
        SmartDashboard.putNumber("Shooter Intake Velocity", intakeEncoder.getVelocity());
    }
}
