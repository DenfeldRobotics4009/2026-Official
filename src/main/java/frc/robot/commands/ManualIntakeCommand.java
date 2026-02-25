package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.IntakeSubsystem.IntakeAngle;

public class ManualIntakeCommand extends Command{
    private IntakeSubsystem intake;
    private double speed;


    public ManualIntakeCommand(IntakeSubsystem intake, double speed){
        this.intake = intake;
        this.speed = speed;
        addRequirements(intake);
    }

    @Override
    public void execute () {
        intake.setIntakePositionSpeed(speed);
    }

    @Override
    public void end (boolean interrupted) {
        intake.setIntakePositionSpeed(0.0);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
    
}
