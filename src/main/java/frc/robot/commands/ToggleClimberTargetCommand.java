package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.ClimberSubsystem.ClimberSetpoint;

public class ToggleClimberTargetCommand extends Command{
    private boolean climberDown = true;
    private boolean isDone = false;

    public ToggleClimberTargetCommand(){
    }

    @Override
    public void execute () {
        // If the intake is currently down, set intake target to up.
        if (climberDown) {
            climberDown = false;
            ClimberSubsystem.getInstance().setClimberTarget(ClimberSetpoint.UP);
        // If the intake is currently up, set intake target to down.
        } else {
            climberDown = true;
            ClimberSubsystem.getInstance().setClimberTarget(ClimberSetpoint.DOWN);
        }
        isDone = true;
    }

    @Override
    public boolean isFinished() {
        return isDone;
    }
    
}
