package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.IntakeSubsystem.IntakeAngle;

public class ToggleIntakePosition extends Command{


    public ToggleIntakePosition(){
    }

    @Override
    public void execute () {
        // If the intake is currently up, set intake target to down.
        if (IntakeSubsystem.getInstance().getIntakeTarget() == IntakeAngle.UP) {
   
            IntakeSubsystem.getInstance().setIntakeTarget(IntakeAngle.DOWN);
        // If the intake is currently down, set intake target to up.
        } else {
        
            IntakeSubsystem.getInstance().setIntakeTarget(IntakeAngle.UP);
        }

    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
