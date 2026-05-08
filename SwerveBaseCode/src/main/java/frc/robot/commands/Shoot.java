package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;

public class Shoot extends Command {
    private final Shooter s_Shooter;

    public Shoot(Shooter shooter) {
        this.s_Shooter = shooter;
        addRequirements(s_Shooter);
    }
    
    @Override
    public void initialize() {
    }

    @Override
    public void execute() {
        s_Shooter.shoot();
    }   
    
    @Override
    public void end(boolean interrupted) {
        s_Shooter.stop();
    }

     @Override
     public boolean isFinished() {
        return false;
     }
}
