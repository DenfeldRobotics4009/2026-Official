package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Intake.IntakeAngle;

public class SetIntakePosition extends Command{


    public SetIntakePosition(){
    }

    @Override
    public void execute () {
        // If the intake is currently up, set intake target to down.
        if (Intake.getInstance().getIntakeTarget() == IntakeAngle.UP) {
   
            Intake.getInstance().setIntakeTarget(IntakeAngle.DOWN);
        // If the intake is currently down, set intake target to up.
        } else {
        
            Intake.getInstance().setIntakeTarget(IntakeAngle.UP);
        }

    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
