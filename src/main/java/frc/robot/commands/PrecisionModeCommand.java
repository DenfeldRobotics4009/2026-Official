package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveTrain;

public class PrecisionModeCommand extends Command{

    public PrecisionModeCommand(){

    }

    @Override
    public void end(boolean interrupted) {
        DriveTrain.getInstance().setPrecisionMode(false);
    }

    @Override
    public void execute() {
        DriveTrain.getInstance().setPrecisionMode(true);
    }

    @Override
    public void initialize() {
        super.initialize();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
