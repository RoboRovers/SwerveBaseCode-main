package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Util.Constants.ShooterConstants;
import frc.robot.subsystems.Shooter;

public class Shoot extends Command {
    private static Timer timer = new Timer();
    private final Shooter s_Shooter;

    public Shoot(Shooter shooter) {
        this.s_Shooter = shooter;
        addRequirements(s_Shooter);
    }
    
    @Override
    public void initialize() {
        if (!(timer.get() == 0))
        {
            timer.restart();
        }
        else
        {
            timer.start();
        }
        s_Shooter.shootIndex.set(0);
    }

    @Override
    public void execute() {
        s_Shooter.shoot();
        if (timer.hasElapsed(1.0))
        {
            s_Shooter.shootIndex.set(ShooterConstants.shootIndexSpeed);
        }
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
