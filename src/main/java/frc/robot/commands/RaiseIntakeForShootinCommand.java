package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.IntakeSubsystem.IntakeAngle;

public class RaiseIntakeForShootinCommand extends Command{


    public RaiseIntakeForShootinCommand(){

    }

    @Override
    public void execute () {
        IntakeSubsystem.getInstance().setIntakeTarget(IntakeAngle.MIDDLE);

    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
