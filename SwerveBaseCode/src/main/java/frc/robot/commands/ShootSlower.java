package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;

public class ShootSlower extends Command{
    private final Shooter s_Shooter;
    private double delta = 0.04;

    public ShootSlower (Shooter shooter) {
        this.s_Shooter = shooter;
        addRequirements(s_Shooter);
    }

    @Override
    public void initialize() {
        s_Shooter.setSpeed(s_Shooter.getSpeed() - delta);
    }

     @Override
     public boolean isFinished() {
        return true;
     }
}
