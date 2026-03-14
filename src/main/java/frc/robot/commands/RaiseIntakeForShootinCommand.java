package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.ClimberSubsystem.ClimberSetpoint;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.IntakeSubsystem.IntakeAngle;

public class RaiseIntakeForShootinCommand extends Command{

    public RaiseIntakeForShootinCommand(){
    }

    @Override
    public void execute () {
        // If the intake is currently down, set intake target to middle from down.
        if (IntakeSubsystem.getInstance().getIntakeTarget() == IntakeAngle.DOWN) {
   
            IntakeSubsystem.getInstance().setIntakeTarget(IntakeAngle.MIDDLEfromDOWN);
        // If the intake is currently up, set intake target to middle from up.
        } else {
            IntakeSubsystem.getInstance().setIntakeTarget(IntakeAngle.MIDDLEfromUP);
        }

    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
