package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AgitatorSubsystem;

public class FeedShooterCommand extends Command{
    private AgitatorSubsystem m_agitatorSubsystem;
    private double agitatorSpeed;
    private double assistorSpeed;
        public FeedShooterCommand(AgitatorSubsystem agitatorSubsystem, double agitatorSpeed, double assistorSpeed ) {
        this.m_agitatorSubsystem = agitatorSubsystem;
        this.agitatorSpeed = agitatorSpeed;
        this.assistorSpeed = assistorSpeed;
    }

    @Override
    public void end(boolean interrupted) {
        m_agitatorSubsystem.setAgitatorSpeed(0);
        m_agitatorSubsystem.setAssistorSpeed(0);
    }
    @Override
    public void execute() {
        m_agitatorSubsystem.setAgitatorSpeed(agitatorSpeed);
        m_agitatorSubsystem.setAssistorSpeed(assistorSpeed);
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
