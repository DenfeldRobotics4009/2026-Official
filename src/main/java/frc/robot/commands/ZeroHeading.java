package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveTrain;

public class ZeroHeading extends Command{

    public ZeroHeading() {
    }

        @Override
    public void end(boolean interrupted) {
    }
    @Override
    public void execute() {
        DriveTrain.getInstance().zeroHeading();
    }

    @Override
    public void initialize() {
        super.initialize();
    }

    @Override
    public boolean isFinished() {
        return true;
    }

}
