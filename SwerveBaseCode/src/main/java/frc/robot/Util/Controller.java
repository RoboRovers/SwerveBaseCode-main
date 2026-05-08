package frc.robot.Util;

import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Util.RobotMap.Map_Controller;

public class Controller {
    public CommandJoystick leftStick, rightStick;
    public CommandXboxController xbox;
    public Trigger zeroHeading, FO_toggle, resetWheels,
                    shootStart, shootStop, shootInc, shootDec;

    public Controller()
    {
        leftStick = new CommandJoystick(Map_Controller.Left_Joystick); 
        rightStick = new CommandJoystick(Map_Controller.Right_Joystick); 
        xbox = new CommandXboxController(Map_Controller.Xbox_Controller);

        shootStart = xbox.x();
        shootStop = xbox.b();
        shootInc = xbox.leftBumper();
        shootDec = xbox.rightBumper();

        zeroHeading = leftStick.button(5);
        FO_toggle   = leftStick.button(6);
        resetWheels = leftStick.button(7);
    }
}
