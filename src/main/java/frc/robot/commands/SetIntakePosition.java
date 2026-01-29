package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Intake.IntakeAngle;

public class SetIntakePosition extends Command{
    private boolean intakeUp = true;
    private boolean isDone = false;

    public SetIntakePosition(){
    }

    @Override
    public void execute () {
        // If the intake is currently up, set intake target to down.
        if (intakeUp) {
            intakeUp = false;
            Intake.getInstance().setIntakeTarget(IntakeAngle.DOWN);
        // If the intake is currently down, set intake target to up.
        } else {
            intakeUp = true;
            Intake.getInstance().setIntakeTarget(IntakeAngle.UP);
        }
        isDone = true;
    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
