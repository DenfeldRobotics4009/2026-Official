package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class SpinAssistorCommand extends Command{
    private double assistorSpeed;
    private AgitatorSubsystem m_AgitatorSubsystem;

    public SpinAssistorCommand(AgitatorSubsystem agitatorSubsystem, double assistorSpeed){
        this.assistorSpeed = assistorSpeed;
        this.m_AgitatorSubsystem = agitatorSubsystem;
    }

    @Override
    public void end(boolean interrupted) {
        m_AgitatorSubsystem.setAssistorSpeed(0);
    }

    @Override
    public void execute(){
        m_AgitatorSubsystem.setAssistorSpeed(assistorSpeed);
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
